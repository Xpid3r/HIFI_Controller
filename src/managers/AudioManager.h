#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "AppState.h"
#include "audio/audio_i2s.h"
#include "freertos/semphr.h"

enum class AudioLoopEvent : uint8_t {
    None = 0,
    AudioReady,
    AudioLost
};

class AudioManager {
public:
    bool init();
    void start();
    void stop();
    void setSource(AudioSource source);
    void setVolumeDb(float volumeDb);
    void setEqEnabled(bool enabled);
    bool triggerTestTone();
    bool manualResync();
    AudioLoopEvent process(const AppState& state);
    [[nodiscard]] bool wantsRealtimeService() const;
    [[nodiscard]] bool signalPresent() const;
    [[nodiscard]] uint16_t inputPeakPermille() const;
    [[nodiscard]] bool clipWarningActive() const;
    [[nodiscard]] uint32_t clipEventCount() const;
    [[nodiscard]] bool testToneActive() const;

    [[nodiscard]] bool psramAvailable() const;
    [[nodiscard]] std::size_t workingBufferBytes() const;

private:
    bool lock() const;
    void unlock() const;
    void armStartupPrimeLocked();
    void clearRuntimeStateLocked();
    void restartHardwareLocked();
    void logStartupDebugProfileLocked() const;
    void clearInputMeter();
    void clearTestTone();
    void fillTestToneBuffer(std::size_t bytesToWrite);
    void fillSilentBuffer(std::size_t bytesToWrite);
    void consumeTestToneFrames(std::size_t bytesWritten);
    void updateInputMeter(uint16_t blockPeakPermille);
    void maybeLogTransferWarning(esp_err_t transferErr);

    AudioSource activeSource_ {AudioSource::None};
    float volumeDb_ {config::kDefaultVolumeDb};
    bool eqEnabled_ {false};
    bool processingActive_ {false};
    bool lastAudioValid_ {false};
    bool psramAvailable_ {false};
    std::size_t workingBufferBytes_ {0};
    bool signalPresent_ {false};
    uint16_t inputPeakPermille_ {0};
    uint32_t clipWarningBlocksRemaining_ {0};
    uint32_t clipEventCount_ {0};
    bool actualClipActive_ {false};
    uint32_t rxTimeoutCount_ {0};
    uint32_t lastDebugLogMs_ {0};
    uint32_t startupPrimeBlocksRemaining_ {0};
    uint8_t startupMandatoryRestartPassesRemaining_ {0};
    uint32_t startupRecoveryBlocksRemaining_ {0};
    uint8_t startupResyncAttempts_ {0};
    bool startupFailureLatched_ {false};
    bool startupPersistentIssueLogged_ {false};
    bool startupLateDiagnosticLogged_ {false};
    uint32_t postLiveDiagnosticBlocksRemaining_ {0};
    bool postLiveDiagnosticLogged_ {false};
    bool livePassthroughStarted_ {false};
    uint32_t testToneFramesRemaining_ {0};
    float testTonePhaseRad_ {0.0f};
    std::array<std::uint8_t, config::kAudioTransferBlockBytes> toneBuffer_ {};
    std::array<std::uint8_t, config::kAudioTransferBlockBytes> silentBuffer_ {};
    audio::AudioI2s lineI2s_ {};
    mutable SemaphoreHandle_t mutex_ {nullptr};
};
