#include "managers/AudioManager.h"

#include "config.h"
#include "esp_heap_caps.h"
#include "esp_log.h"

namespace {
constexpr const char* TAG = "AudioManager";
}

bool AudioManager::init() {
    psramAvailable_ = heap_caps_get_total_size(MALLOC_CAP_SPIRAM) > 0;
    workingBufferBytes_ =
        psramAvailable_ ? config::kAudioBufferBytesPsram : config::kAudioBufferBytesInternal;

    ESP_LOGI(TAG,
             "Audio init placeholder, PSRAM=%d, work buffer=%u bytes",
             psramAvailable_,
             static_cast<unsigned>(workingBufferBytes_));
    ESP_LOGI(TAG, "TODO: configure I2S0 for line in/out and I2S1 for BT input");
    return true;
}

void AudioManager::start() {
    processingActive_ = true;
}

void AudioManager::stop() {
    processingActive_ = false;
    lastAudioValid_ = false;
    writeSilence();
}

void AudioManager::setSource(const AudioSource source) {
    activeSource_ = source;
    ESP_LOGI(TAG, "Active source -> %s", toString(source));
}

void AudioManager::setVolumeDb(const float volumeDb) {
    volumeDb_ = volumeDb;
}

void AudioManager::setEqEnabled(const bool enabled) {
    eqEnabled_ = enabled;
}

AudioLoopEvent AudioManager::process(const AppState& state) {
    if (state.powerState != PowerState::Run || activeSource_ == AudioSource::None) {
        writeSilence();
        processingActive_ = false;
        if (lastAudioValid_) {
            lastAudioValid_ = false;
            return AudioLoopEvent::AudioLost;
        }
        return AudioLoopEvent::None;
    }

    processingActive_ = true;
    if (activeSource_ != state.selectedSource) {
        activeSource_ = state.selectedSource;
    }

    bool hasInput = false;
    switch (activeSource_) {
        case AudioSource::LineIn1:
        case AudioSource::LineIn2:
        case AudioSource::LineIn3:
            hasInput = readLineIn();
            break;
        case AudioSource::Bluetooth:
            hasInput = state.bluetooth.status == BluetoothStatus::Connected && readBluetoothIn();
            break;
        case AudioSource::None:
        default:
            hasInput = false;
            break;
    }

    if (!hasInput) {
        writeSilence();
        if (lastAudioValid_) {
            lastAudioValid_ = false;
            return AudioLoopEvent::AudioLost;
        }
        return AudioLoopEvent::None;
    }

    dspProcess();
    writeOutput();

    if (!lastAudioValid_) {
        lastAudioValid_ = true;
        return AudioLoopEvent::AudioReady;
    }

    return AudioLoopEvent::None;
}

bool AudioManager::psramAvailable() const {
    return psramAvailable_;
}

std::size_t AudioManager::workingBufferBytes() const {
    return workingBufferBytes_;
}

bool AudioManager::readLineIn() {
    // TODO: Read a frame block from I2S0 RX (Pmod I2S2 ADC path).
    return true;
}

bool AudioManager::readBluetoothIn() {
    // TODO: Read a frame block from I2S1 RX fed by the Bluetooth ESP32 appliance.
    return true;
}

void AudioManager::dspProcess() {
    // TODO: Apply gain, EQ, limiter, and optional FFT tap for lighting/spectrum UI.
    (void)volumeDb_;
    (void)eqEnabled_;
}

void AudioManager::writeOutput() {
    // TODO: Write processed frames to I2S0 TX for the output DAC/amplifier path.
}

void AudioManager::writeSilence() {
    // TODO: Push silence or stop DMA cleanly during standby, source changes, and faults.
}
