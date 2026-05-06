#include "managers/AudioManager.h"

#include <algorithm>
#include <cmath>
#include <cinttypes>

#include "board_pins.h"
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
constexpr uint32_t kBtClipDiagnosticLogPeriodMs = 1000;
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

bool sourceUsesI2sPassthrough(const AudioSource source) {
    return source == AudioSource::LineIn1 || source == AudioSource::Bluetooth;
}

const char* activeAudioPathName(const AudioSource source) {
    return source == AudioSource::Bluetooth ? "BT I2S handoff" : "Pmod I2S2 line-in";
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

std::int32_t unpackTransportSample24(const std::uint8_t* const bytes) {
    const std::uint32_t rawWord = static_cast<std::uint32_t>(bytes[0]) |
                                  (static_cast<std::uint32_t>(bytes[1]) << 8U) |
                                  (static_cast<std::uint32_t>(bytes[2]) << 16U) |
                                  (static_cast<std::uint32_t>(bytes[3]) << 24U);
    return static_cast<std::int32_t>(rawWord) >> 8;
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
    clipWarningBlocksRemaining_ = 0;
    clipBackoffRepeatBlocksRemaining_ = 0;
    actualClipActive_ = false;
    lastAudioValid_ = false;
    clearInputMeter();
}

void AudioManager::clearRuntimeStateLocked() {
    rxTimeoutCount_ = 0;
    lastDebugLogMs_ = 0;
    lastBtClipDiagLogMs_ = 0;
    clipWarningBlocksRemaining_ = 0;
    clipBackoffRepeatBlocksRemaining_ = 0;
    actualClipActive_ = false;
    startupPrimeBlocksRemaining_ = 0;
    startupRecoveryBlocksRemaining_ = 0;
    startupFailureLatched_ = false;
    startupPersistentIssueLogged_ = false;
    clearInputMeter();
    clearTestTone();
    eqProcessor_.reset();
}

bool AudioManager::configureActiveRouteLocked() {
    gpio_num_t rxDinPin = board::kI2S0Din;
    std::uint32_t sampleRateHz = config::kAudioSampleRateHz;
    audio::AudioWireFormat rxWireFormat = audio::AudioWireFormat::Slot24In32;
    audio::AudioWireFormat txWireFormat = audio::AudioWireFormat::Slot24In32;

    if (activeSource_ == AudioSource::Bluetooth) {
        rxDinPin = board::kBtAudioDin;
        sampleRateHz = btSampleRateHz_ != 0 ? btSampleRateHz_ : config::kAudioSampleRateHz;
        rxWireFormat = audio::AudioWireFormat::Slot24In32;
    }

    bool changed = false;
    changed |= lineI2s_.setRxDinPin(rxDinPin);
    changed |= lineI2s_.setSampleRateHz(sampleRateHz);
    changed |= lineI2s_.setRxWireFormat(rxWireFormat);
    changed |= lineI2s_.setTxWireFormat(txWireFormat);
    return changed;
}

void AudioManager::restartHardwareLocked() {
    lineI2s_.stop();
    clearRuntimeStateLocked();
    lastAudioValid_ = false;
    (void)configureActiveRouteLocked();
    if (processingActive_ && lineI2s_.start()) {
        armStartupPrimeLocked();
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
    lastBtClipDiagLogMs_ = 0;
    clipWarningBlocksRemaining_ = 0;
    clipBackoffRepeatBlocksRemaining_ = 0;
    clipEventCount_ = 0;
    actualClipActive_ = false;
    startupResyncAttempts_ = 0;
    startupMandatoryRestartPassesRemaining_ = 0;
    livePassthroughStarted_ = false;
    btSampleRateHz_ = 0;
    eqBandGainDb_ = makeDefaultEqBandGains();
    eqProcessor_.setSampleRateHz(config::kAudioSampleRateHz);
    eqProcessor_.setEnabled(eqEnabled_);
    eqProcessor_.setBandGainsDb(eqBandGainDb_);
    clearInputMeter();
    clearTestTone();
    silentBuffer_.fill(0);
    (void)configureActiveRouteLocked();

    ESP_LOGI(TAG,
             "Audio step-1 ready: I2S passthrough engine at %u Hz, %u-bit in %u-bit slots, block=%u bytes, DMA=%u bytes, PSRAM=%d",
             config::kAudioSampleRateHz,
             config::kAudioSampleBits,
             config::kAudioSlotBits,
             static_cast<unsigned>(workingBufferBytes_),
             static_cast<unsigned>(config::kAudioDmaRingBytes),
             psramAvailable_);
    ESP_LOGI(TAG, "Line-in passthrough is active today, and the Bluetooth I2S handoff can now reuse the same DAC path");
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
    (void)configureActiveRouteLocked();

    const bool wasRunning = lineI2s_.isRunning();
    if (!wasRunning && !lineI2s_.start()) {
        processingActive_ = false;
        clearInputMeter();
        ESP_LOGE(TAG, "Failed to start active I2S audio path");
    } else if (!wasRunning) {
        // Let the codec clocks and the first RX/TX DMA blocks settle while we
        // are still muted. This keeps the first user-audible start consistent
        // across cold boots without affecting later source changes.
        startupResyncAttempts_ = 0;
        startupMandatoryRestartPassesRemaining_ = config::kAudioStartupMandatoryRestartPasses;
        armStartupPrimeLocked();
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
    const bool routeChanged = configureActiveRouteLocked();
    if (routeChanged && processingActive_ && lineI2s_.isRunning()) {
        ESP_LOGI(TAG,
                 "Reconfiguring audio route for %s (RX DIN=%d rate=%lu Hz)",
                 activeAudioPathName(source),
                 static_cast<int>(lineI2s_.rxDinPin()),
                 static_cast<unsigned long>(lineI2s_.sampleRateHz()));
        restartHardwareLocked();
    } else if (sourceUsesPmodPassthrough(source) && processingActive_ && lineI2s_.isRunning() &&
               !livePassthroughStarted_) {
        startupResyncAttempts_ = 0;
        startupMandatoryRestartPassesRemaining_ = config::kAudioStartupMandatoryRestartPasses;
        ESP_LOGI(TAG, "Re-priming Pmod I2S2 before first live Line In handoff");
        restartHardwareLocked();
    }
    unlock();
}

void AudioManager::setBluetoothSampleRateHz(const uint16_t sampleRateHz) {
    if (!lock()) {
        return;
    }

    if (btSampleRateHz_ == sampleRateHz) {
        unlock();
        return;
    }

    btSampleRateHz_ = sampleRateHz;
    const bool routeChanged = configureActiveRouteLocked();
    if (routeChanged && activeSource_ == AudioSource::Bluetooth && processingActive_ && lineI2s_.isRunning()) {
        ESP_LOGI(TAG,
                 "Restarting BT audio path for negotiated sample rate %u Hz",
                 static_cast<unsigned>(lineI2s_.sampleRateHz()));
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
    eqProcessor_.setEnabled(enabled);
    eqProcessor_.reset();
    unlock();
}

void AudioManager::setEqBandGain(const uint8_t bandIndex, const float gainDb) {
    if (!lock()) {
        return;
    }

    if (bandIndex < eqBandGainDb_.size()) {
        eqBandGainDb_[bandIndex] = std::clamp(gainDb, config::kEqBandMinDb, config::kEqBandMaxDb);
        eqProcessor_.setBandGainDb(bandIndex, eqBandGainDb_[bandIndex]);
    }
    unlock();
}

void AudioManager::setEqBandGains(const std::array<float, config::kEqBandCount>& gainsDb) {
    if (!lock()) {
        return;
    }

    for (std::size_t index = 0; index < eqBandGainDb_.size(); ++index) {
        eqBandGainDb_[index] = std::clamp(gainsDb[index], config::kEqBandMinDb, config::kEqBandMaxDb);
    }
    eqProcessor_.setBandGainsDb(eqBandGainDb_);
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

    const bool shouldRunHardware = processingActive_;
    const bool shouldRunPassthrough =
        shouldRunHardware && state.powerState == PowerState::Run && sourceUsesI2sPassthrough(activeSource_);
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
    esp_err_t transferErr = ESP_OK;
    const bool manualEqPath = shouldUseManualEqPath(shouldRunPassthrough, startupFailureLatched, softwareMuted);
    if (manualEqPath) {
        eqProcessor_.setSampleRateHz(lineI2s_.sampleRateHz());

        std::size_t bytesRead = 0;
        transferErr =
            lineI2s_.readRxBlock(rxBuffer_.data(), rxBuffer_.size(), &bytesRead, &blockPeakPermille);
        if (transferErr == ESP_OK) {
            bytesTransferred = bytesRead;
            const std::size_t frameCount = bytesRead / kTransportFrameBytes;
            const uint8_t rxShiftRightBits = lineI2s_.rxShiftRightBits();
            const std::size_t sampleCount = frameCount * config::kAudioChannelCount;

            for (std::size_t sampleIndex = 0; sampleIndex < sampleCount; ++sampleIndex) {
                std::int32_t sample24 =
                    unpackTransportSample24(rxBuffer_.data() + (sampleIndex * kTransportSampleBytes));
                if (rxShiftRightBits != 0) {
                    sample24 >>= rxShiftRightBits;
                }
                eqSampleBuffer_[sampleIndex] = sample24;
            }

            eqProcessor_.processInterleaved(eqSampleBuffer_.data(), frameCount);

            for (std::size_t sampleIndex = 0; sampleIndex < sampleCount; ++sampleIndex) {
                packTransportSample24(processedBuffer_.data() + (sampleIndex * kTransportSampleBytes),
                                      eqSampleBuffer_[sampleIndex]);
            }

            transferErr =
                lineI2s_.writeTxBlock(processedBuffer_.data(), bytesRead, nullptr, txGainQ16, &txClipped);
        }
    } else {
        transferErr =
            lineI2s_.passthroughBlock(&bytesTransferred, &blockPeakPermille, txOverrideBytes, txGainQ16, &txClipped);
    }
    if (transferErr != ESP_OK) {
        actualClipActive_ = false;
        if (transferErr == ESP_ERR_TIMEOUT) {
            rxTimeoutCount_ += 1;
        }
        maybeLogTransferWarning(transferErr);
        if (transferErr != ESP_ERR_TIMEOUT) {
            ESP_LOGW(TAG, "%s block failed: %s", activeAudioPathName(activeSource_), esp_err_to_name(transferErr));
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
                         "Restarting %s startup prime after %s (%u/%u)",
                         activeAudioPathName(activeSource_),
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
                             "Startup RX slot misalignment persisted after %u retries",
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
                     "Startup RX corruption persisted after %u retries; latching startup failure until the next audio-path restart",
                     static_cast<unsigned>(startupResyncAttempts_));
            unlock();
            return AudioLoopEvent::None;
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
                         "Restarting %s after suspicious startup clipping (%u/%u, peak=%u%%, vol=%.1f dB)",
                         activeAudioPathName(activeSource_),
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
    if (actualClipDetected && (clipBackoffRepeatBlocksRemaining_ == 0 || !actualClipActive_)) {
        clipEventCount_ += 1;
        clipBackoffRepeatBlocksRemaining_ = config::kAudioClipBackoffRepeatBlocks;
        if (activeSource_ == AudioSource::Bluetooth) {
            // Retain a low-rate forensic log for BT clipping while the receive-path suppressor
            // remains a mitigation layer rather than a verified root-cause fix.
            const uint32_t nowMs = esp_log_timestamp();
            if ((nowMs - lastBtClipDiagLogMs_) >= kBtClipDiagnosticLogPeriodMs || lastBtClipDiagLogMs_ == 0) {
                const auto stereoPeaks = lineI2s_.lastStereoPeakSnapshot();
                ESP_LOGW(TAG,
                         "BT clip event: peak=%u%% L=%u%% R=%u%% tx_clip=%d vol=%.1f dB",
                         static_cast<unsigned>((blockPeakPermille + 5U) / 10U),
                         static_cast<unsigned>((stereoPeaks.rxPeakPermille[0] + 5U) / 10U),
                         static_cast<unsigned>((stereoPeaks.rxPeakPermille[1] + 5U) / 10U),
                         txClipped ? 1 : 0,
                         static_cast<double>(volumeDb_));
                lineI2s_.logCurrentRxDiagnostic("BT clip RX slot diag");
                lastBtClipDiagLogMs_ = nowMs;
            }
        }
    }
    actualClipActive_ = actualClipDetected;

    if (actualClipDetected) {
        clipWarningBlocksRemaining_ = config::kAudioClipHoldBlocks;
        if (clipBackoffRepeatBlocksRemaining_ > 0) {
            clipBackoffRepeatBlocksRemaining_ -= 1;
        }
    } else if (clipWarningBlocksRemaining_ > 0) {
        clipWarningBlocksRemaining_ -= 1;
        clipBackoffRepeatBlocksRemaining_ = 0;
    } else {
        clipBackoffRepeatBlocksRemaining_ = 0;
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
        }
        ESP_LOGI(TAG,
                 "%s stream is live (input peak %u%%)",
                 activeAudioPathName(activeSource_),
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

bool AudioManager::shouldUseManualEqPath(const bool shouldRunPassthrough,
                                         const bool startupFailureLatched,
                                         const bool softwareMuted) const {
    return shouldRunPassthrough && eqEnabled_ && !startupFailureLatched && !softwareMuted &&
           testToneFramesRemaining_ == 0 && startupPrimeBlocksRemaining_ == 0;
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
