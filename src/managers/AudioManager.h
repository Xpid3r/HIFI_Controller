#pragma once

#include <cstddef>

#include "AppState.h"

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
    AudioLoopEvent process(const AppState& state);

    [[nodiscard]] bool psramAvailable() const;
    [[nodiscard]] std::size_t workingBufferBytes() const;

private:
    bool readLineIn();
    bool readBluetoothIn();
    void dspProcess();
    void writeOutput();
    void writeSilence();

    AudioSource activeSource_ {AudioSource::None};
    float volumeDb_ {-24.0f};
    bool eqEnabled_ {false};
    bool processingActive_ {false};
    bool lastAudioValid_ {false};
    bool psramAvailable_ {false};
    std::size_t workingBufferBytes_ {0};
};
