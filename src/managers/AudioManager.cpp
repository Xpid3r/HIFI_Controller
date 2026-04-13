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
constexpr std::uint32_t kUnityGainQ16 = 1U << 16;
constexpr std::size_t kTransportSampleBytes = config::kAudioSampleBytes;
constexpr std::size_t kTransportFrameBytes = config::kAudioChannelCount * kTransportSampleBytes;
constexpr uint32_t kAudioTestToneFrames =
    (config::kAudioSampleRateHz * config::kAudioTestToneDurationMs) / 1000U;
constexpr float kAudioTestTonePhaseStep =
    kTwoPi * static_cast<float>(config::kAudioTestToneFrequencyHz) / static_cast<float>(config::kAudioSampleRateHz);
constexpr std::int32_t kAudioTestToneAmplitude24 =
    static_cast<std::int32_t>((static_cast<std::int64_t>(kAudioFullScale24) * config::kAudioTestToneAmplitudePermille) /
                              1000LL);
constexpr uint32_t kLateStartupDiagnosticLeadBlocks = 2;
constexpr uint32_t kPostLiveDiagnosticDelayMs = 1500;
constexpr uint32_t kPostLiveDiagnosticDelayBlocks =
    (kPostLiveDiagnosticDelayMs + config::kAudioBlockDurationMs - 1U) / config::kAudioBlockDurationMs;

bool sourceUsesPmodPassthrough(const AudioSource source) {
    return source == AudioSource::LineIn1;
}

std::uint32_t gainDbToQ16(const float gainDb) {
    const float gainLinear = std::pow(10.0f, gainDb / 20.0f);
    const float gainQ16 = gainLinear * static_cast<float>(kUnityGainQ16);
    return static_cast<std::uint32_t>(std::max<long>(0L, std::lround(gainQ16)));
}

std::uint32_t volumeDbToGainQ16(const float volumeDb) {
    const float clampedVolumeDb = std::clamp(volumeDb, config::kVolumeMinDb, config::kVolumeMaxDb);
    if (clampedVolumeDb <= config::kVolumeMinDb) {
        return 0;
    }

    return gainDbToQ16(clampedVolumeDb);
}

void packTransportSample24(std::uint8_t* const bytes, const std::int32_t sample24) {
    const std::uint32_t raw24 = static_cast<std::uint32_t>(sample24) & 0x00FFFFFFU;
    const std::uint32_t rawWord = raw24 << 8U;
    bytes[0] = static_cast<std::uint8_t>(rawWord & 0xFFU);
    bytes[1] = static_cast<std::uint8_t>((rawWord >> 8U) & 0xFFU);
    bytes[2] = static_cast<std::uint8_t>((rawWord >> 16U) & 0xFFU);
    bytes[3] = static_cast<std::uint8_t>((rawWord >> 24U) & 0xFFU);
}

bool clipAtLowInputLooksCorrupt(const uint16_t blockPeakPermille, const std::uint32_t txGainQ16) {
    if (txGainQ16 <= kUnityGainQ16) {
        return true;
    }

    constexpr uint16_t kSuspiciousClipMarginPermille = 30;
    const std::uint32_t expectedClipPermille = (1000U * kUnityGainQ16 + (txGainQ16 - 1U)) / txGainQ16;
    return static_cast<std::uint32_t>(blockPeakPermille) + kSuspiciousClipMarginPermille < expectedClipPermille;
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

void AudioManager::armStartupPrimeLocked() {
    startupPrimeBlocksRemaining_ = config::kAudioStartupPrimeBlocks;
    startupRecoveryBlocksRemaining_ = config::kAudioStartupRecoveryBlocks;
    startupFailureLatched_ = false;
    startupPersistentIssueLogged_ = false;
    startupLateDiagnosticLogged_ = false;
    postLiveDiagnosticBlocksRemaining_ = 0;
    postLiveDiagnosticLogged_ = false;
    clipWarningBlocksRemaining_ = 0;
    actualClipActive_ = false;
    lastAudioValid_ = false;
    clearInputMeter();
}

void AudioManager::clearRuntimeStateLocked() {
    rxTimeoutCount_ = 0;
    lastDebugLogMs_ = 0;
    clipWarningBlocksRemaining_ = 0;
    actualClipActive_ = false;
    startupPrimeBlocksRemaining_ = 0;
    startupRecoveryBlocksRemaining_ = 0;
    startupFailureLatched_ = false;
    startupPersistentIssueLogged_ = false;
    startupLateDiagnosticLogged_ = false;
    postLiveDiagnosticBlocksRemaining_ = 0;
    postLiveDiagnosticLogged_ = false;
    clearInputMeter();
    clearTestTone();
}

void AudioManager::restartHardwareLocked() {
    lineI2s_.stop();
    clearRuntimeStateLocked();
    lastAudioValid_ = false;
    if (processingActive_ && lineI2s_.start()) {
        armStartupPrimeLocked();
    }
}

void AudioManager::logStartupDebugProfileLocked() const {
    ESP_LOGI(TAG,
             "Startup debug profile: extra_muted_passes=%u restart_off=%u ms tx_warmup=%u ms retries=%u",
             static_cast<unsigned>(config::kAudioStartupMandatoryRestartPasses),
             static_cast<unsigned>(config::kAudioRestartOffMs),
             static_cast<unsigned>(config::kAudioTxWarmupMs),
             static_cast<unsigned>(config::kAudioStartupResyncMaxRetries));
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
    clipWarningBlocksRemaining_ = 0;
    clipEventCount_ = 0;
    actualClipActive_ = false;
    startupResyncAttempts_ = 0;
    startupMandatoryRestartPassesRemaining_ = 0;
    livePassthroughStarted_ = false;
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
    ESP_LOGI(TAG, "Bluetooth, EQ, and routing remain disabled in this bring-up step");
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

    const bool wasRunning = lineI2s_.isRunning();
    if (!wasRunning && !lineI2s_.start()) {
        processingActive_ = false;
        clearInputMeter();
        ESP_LOGE(TAG, "Failed to start Pmod I2S2 passthrough");
    } else if (!wasRunning) {
        // Let the codec clocks and the first RX/TX DMA blocks settle while we
        // are still muted. This keeps the first user-audible start consistent
        // across cold boots without affecting later source changes.
        startupResyncAttempts_ = 0;
        startupMandatoryRestartPassesRemaining_ = config::kAudioStartupMandatoryRestartPasses;
        armStartupPrimeLocked();
        logStartupDebugProfileLocked();
    }
    unlock();
}

void AudioManager::stop() {
    if (!lock()) {
        return;
    }

    processingActive_ = false;
    startupResyncAttempts_ = 0;
    startupMandatoryRestartPassesRemaining_ = 0;
    livePassthroughStarted_ = false;
    clearRuntimeStateLocked();
    lastAudioValid_ = false;
    lineI2s_.stop();
    unlock();
}

void AudioManager::setSource(const AudioSource source) {
    if (!lock()) {
        return;
    }

    activeSource_ = source;
    if (sourceUsesPmodPassthrough(source) && processingActive_ && lineI2s_.isRunning() && !livePassthroughStarted_) {
        startupResyncAttempts_ = 0;
        startupMandatoryRestartPassesRemaining_ = config::kAudioStartupMandatoryRestartPasses;
        ESP_LOGI(TAG, "Re-priming Pmod I2S2 before first live Line In handoff");
        restartHardwareLocked();
    }
    unlock();
}

void AudioManager::setVolumeDb(const float volumeDb) {
    if (!lock()) {
        return;
    }
    volumeDb_ = std::clamp(volumeDb, config::kVolumeMinDb, config::kVolumeMaxDb);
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

bool AudioManager::manualResync() {
    if (!lock()) {
        return false;
    }

    if (!processingActive_ || !lineI2s_.isRunning() || !sourceUsesPmodPassthrough(activeSource_)) {
        unlock();
        return false;
    }

    ESP_LOGW(TAG, "Manual Pmod I2S2 resync requested");
    lineI2s_.logCurrentRxDiagnostic("Manual resync pre-restart RX diag");
    startupResyncAttempts_ = 0;
    startupMandatoryRestartPassesRemaining_ = config::kAudioStartupMandatoryRestartPasses;
    livePassthroughStarted_ = false;
    lastAudioValid_ = false;
    clearTestTone();
    restartHardwareLocked();
    const bool running = lineI2s_.isRunning();
    if (running) {
        logStartupDebugProfileLocked();
    }
    unlock();
    return running;
}

AudioLoopEvent AudioManager::process(const AppState& state) {
    if (!lock()) {
        return AudioLoopEvent::None;
    }

    const bool shouldRunHardware = processingActive_;
    const bool shouldRunPassthrough =
        shouldRunHardware && state.powerState == PowerState::Run && sourceUsesPmodPassthrough(activeSource_);
    const bool startupFailureLatched = startupFailureLatched_;
    const bool softwareMuted = state.mute.state != MuteState::Unmuted;
    if (!shouldRunHardware) {
        if (lineI2s_.isRunning()) {
            lineI2s_.stop();
        }
        clearRuntimeStateLocked();
        if (lastAudioValid_) {
            lastAudioValid_ = false;
            unlock();
            return AudioLoopEvent::AudioLost;
        }
        unlock();
        return AudioLoopEvent::None;
    }

    if (!lineI2s_.isRunning() && !lineI2s_.start()) {
        actualClipActive_ = false;
        clearInputMeter();
        if (lastAudioValid_) {
            lastAudioValid_ = false;
            unlock();
            return AudioLoopEvent::AudioLost;
        }
        unlock();
        return AudioLoopEvent::None;
    }

    const bool primingStartup = startupPrimeBlocksRemaining_ > 0;
    const std::uint8_t* txOverrideBytes = nullptr;
    std::uint32_t txGainQ16 = volumeDbToGainQ16(volumeDb_);
    if (primingStartup || startupFailureLatched) {
        fillSilentBuffer(config::kAudioTransferBlockBytes);
        txOverrideBytes = silentBuffer_.data();
    } else if (testToneFramesRemaining_ > 0 && !softwareMuted) {
        fillTestToneBuffer(config::kAudioTransferBlockBytes);
        txOverrideBytes = toneBuffer_.data();
    } else if (softwareMuted || !shouldRunPassthrough) {
        fillSilentBuffer(config::kAudioTransferBlockBytes);
        txOverrideBytes = silentBuffer_.data();
    }

    std::size_t bytesTransferred = 0;
    uint16_t blockPeakPermille = 0;
    bool txClipped = false;
    const esp_err_t transferErr =
        lineI2s_.passthroughBlock(&bytesTransferred, &blockPeakPermille, txOverrideBytes, txGainQ16, &txClipped);
    if (transferErr != ESP_OK) {
        actualClipActive_ = false;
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
        actualClipActive_ = false;
        clearInputMeter();
        if (lastAudioValid_) {
            lastAudioValid_ = false;
            unlock();
            return AudioLoopEvent::AudioLost;
        }
        unlock();
        return AudioLoopEvent::None;
    }

    if (primingStartup) {
        const bool startupSlipDetected = lineI2s_.startupSlipDetected();
        const bool startupSlotMisaligned = lineI2s_.startupSlotMisaligned();
        if (startupSlipDetected || startupSlotMisaligned) {
            if (startupResyncAttempts_ < config::kAudioStartupResyncMaxRetries) {
                startupResyncAttempts_ += 1;
                ESP_LOGW(TAG,
                         "Restarting Pmod I2S2 startup prime after %s (%u/%u)",
                         startupSlotMisaligned ? "slot misalignment" : "framing slip",
                         static_cast<unsigned>(startupResyncAttempts_),
                         static_cast<unsigned>(config::kAudioStartupResyncMaxRetries));
                lineI2s_.clearStartupSlipDetected();
                lineI2s_.clearStartupSlotMisaligned();
                restartHardwareLocked();
                unlock();
                return AudioLoopEvent::None;
            }

            if (!startupPersistentIssueLogged_) {
                if (startupSlipDetected) {
                    ESP_LOGW(TAG,
                             "Startup RX framing slip persisted after %u retries; using software shift fallback",
                             static_cast<unsigned>(startupResyncAttempts_));
                    lineI2s_.logCurrentRxDiagnostic("Persistent startup RX framing slip");
                }
                if (startupSlotMisaligned) {
                    ESP_LOGW(TAG,
                             "Startup RX slot misalignment persisted after %u retries; continuing with current stream",
                             static_cast<unsigned>(startupResyncAttempts_));
                    lineI2s_.logCurrentRxDiagnostic("Persistent startup RX slot misalignment");
                }
                startupPersistentIssueLogged_ = true;
            }

            if (startupSlipDetected) {
                lineI2s_.applyStartupShiftFallback();
                lineI2s_.clearStartupSlipDetected();
            }
            if (startupSlotMisaligned) {
                lineI2s_.clearStartupSlotMisaligned();
            }

            startupFailureLatched_ = true;
            startupPrimeBlocksRemaining_ = 0;
            startupRecoveryBlocksRemaining_ = 0;
            actualClipActive_ = false;
            clearInputMeter();
            lastAudioValid_ = false;
            ESP_LOGE(TAG,
                     "Startup RX corruption persisted after %u retries; latching startup failure until manual resync",
                     static_cast<unsigned>(startupResyncAttempts_));
            unlock();
            return AudioLoopEvent::None;
        }

        if (!startupLateDiagnosticLogged_ && startupPrimeBlocksRemaining_ <= kLateStartupDiagnosticLeadBlocks) {
            lineI2s_.logCurrentRxDiagnostic("Late startup RX diag");
            startupLateDiagnosticLogged_ = true;
        }

        if (startupPrimeBlocksRemaining_ == 1 && startupMandatoryRestartPassesRemaining_ > 0) {
            startupMandatoryRestartPassesRemaining_ -= 1;
            ESP_LOGI(TAG,
                     "Running extra muted startup stabilization pass (%u remaining)",
                     static_cast<unsigned>(startupMandatoryRestartPassesRemaining_));
            restartHardwareLocked();
            unlock();
            return AudioLoopEvent::None;
        }

        startupPrimeBlocksRemaining_ -= 1;
        actualClipActive_ = false;
        clearInputMeter();
        lastAudioValid_ = false;
        unlock();
        return AudioLoopEvent::None;
    }

    if (startupFailureLatched) {
        actualClipActive_ = false;
        clearInputMeter();
        if (lastAudioValid_) {
            lastAudioValid_ = false;
            unlock();
            return AudioLoopEvent::AudioLost;
        }
        unlock();
        return AudioLoopEvent::None;
    }

    if (shouldRunPassthrough && startupRecoveryBlocksRemaining_ > 0) {
        startupRecoveryBlocksRemaining_ -= 1;
        if (txClipped && clipAtLowInputLooksCorrupt(blockPeakPermille, txGainQ16)) {
            if (startupResyncAttempts_ < config::kAudioStartupResyncMaxRetries) {
                startupResyncAttempts_ += 1;
                ESP_LOGW(TAG,
                         "Restarting Pmod I2S2 after suspicious startup clipping (%u/%u, peak=%u%%, vol=%.1f dB)",
                         static_cast<unsigned>(startupResyncAttempts_),
                         static_cast<unsigned>(config::kAudioStartupResyncMaxRetries),
                         static_cast<unsigned>((blockPeakPermille + 5U) / 10U),
                         static_cast<double>(volumeDb_));
                lineI2s_.logCurrentRxDiagnostic("Pre-resync RX slot diag");
                restartHardwareLocked();
                unlock();
                return AudioLoopEvent::None;
            }

            ESP_LOGW(TAG,
                     "Suspicious startup clipping persisted after %u retries; continuing with current stream",
                     static_cast<unsigned>(startupResyncAttempts_));
            startupRecoveryBlocksRemaining_ = 0;
        }
    }

    if (shouldRunPassthrough) {
        updateInputMeter(blockPeakPermille);
    } else {
        clearInputMeter();
    }
    const bool actualClipDetected =
        shouldRunPassthrough && (blockPeakPermille >= config::kAudioClipInputThresholdPermille || txClipped);
    if (actualClipDetected && !actualClipActive_) {
        clipEventCount_ += 1;
    }
    actualClipActive_ = actualClipDetected;

    if (actualClipDetected) {
        clipWarningBlocksRemaining_ = config::kAudioClipHoldBlocks;
    } else if (clipWarningBlocksRemaining_ > 0) {
        clipWarningBlocksRemaining_ -= 1;
    }

    if (shouldRunPassthrough && lastAudioValid_ && postLiveDiagnosticBlocksRemaining_ > 0 && testToneFramesRemaining_ == 0) {
        postLiveDiagnosticBlocksRemaining_ -= 1;
        if (postLiveDiagnosticBlocksRemaining_ == 0 && !postLiveDiagnosticLogged_) {
            lineI2s_.logCurrentRxDiagnostic("Post-live RX diag");
            postLiveDiagnosticLogged_ = true;
        }
    }

    rxTimeoutCount_ = 0;
    if (testToneFramesRemaining_ > 0) {
        consumeTestToneFrames(bytesTransferred);
    }

    if (!shouldRunPassthrough) {
        actualClipActive_ = false;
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
        if (shouldRunPassthrough) {
            livePassthroughStarted_ = true;
            postLiveDiagnosticBlocksRemaining_ = kPostLiveDiagnosticDelayBlocks;
            postLiveDiagnosticLogged_ = false;
        }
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

bool AudioManager::clipWarningActive() const {
    if (!lock()) {
        return false;
    }
    const bool active = clipWarningBlocksRemaining_ > 0;
    unlock();
    return active;
}

uint32_t AudioManager::clipEventCount() const {
    if (!lock()) {
        return 0;
    }
    const uint32_t count = clipEventCount_;
    unlock();
    return count;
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
    const std::size_t frameCount = bytesToWrite / kTransportFrameBytes;
    const std::size_t activeFrames = std::min<std::size_t>(frameCount, testToneFramesRemaining_);
    std::fill_n(toneBuffer_.begin(), bytesToWrite, 0U);

    for (std::size_t frameIndex = 0; frameIndex < activeFrames; ++frameIndex) {
        const float sampleValue = std::sin(testTonePhaseRad_) * static_cast<float>(kAudioTestToneAmplitude24);
        const auto sample24 = static_cast<std::int32_t>(std::lround(sampleValue));
        const std::size_t frameOffset = frameIndex * kTransportFrameBytes;

        packTransportSample24(toneBuffer_.data() + frameOffset, sample24);
        packTransportSample24(toneBuffer_.data() + frameOffset + kTransportSampleBytes, sample24);

        testTonePhaseRad_ += kAudioTestTonePhaseStep;
        if (testTonePhaseRad_ >= kTwoPi) {
            testTonePhaseRad_ -= kTwoPi;
        }
    }
}

void AudioManager::fillSilentBuffer(const std::size_t bytesToWrite) {
    std::fill_n(silentBuffer_.begin(), bytesToWrite, 0U);
}

void AudioManager::consumeTestToneFrames(const std::size_t bytesWritten) {
    const uint32_t framesWritten = static_cast<uint32_t>(bytesWritten / kTransportFrameBytes);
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
    if ((nowMs - lastDebugLogMs_) < config::kAudioWarningLogPeriodMs) {
        return;
    }

    if (transferErr == ESP_ERR_TIMEOUT) {
        ESP_LOGW(TAG, "Audio RX waiting for data: timeouts=%" PRIu32, rxTimeoutCount_);
        lastDebugLogMs_ = nowMs;
    }
}
