#include "audio/audio_i2s.h"

#include <algorithm>
#include <limits>

#include "board_pins.h"
#include "esp_err.h"
#include "esp_log.h"

namespace {
constexpr const char* TAG = "audio_i2s";
constexpr std::uint32_t kAudioFullScale24 = 0x7FFFFF;
constexpr i2s_mclk_multiple_t kAudioMclkMultiple =
    (config::kAudioSlotBits == 32U) ? I2S_MCLK_MULTIPLE_256 : I2S_MCLK_MULTIPLE_384;

esp_err_t logI2sError(const char* const step, const esp_err_t err) {
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "%s failed: %s", step, esp_err_to_name(err));
    }
    return err;
}

std::uint32_t absoluteSampleMagnitude(const std::int32_t sample) {
    return sample >= 0 ? static_cast<std::uint32_t>(sample)
                       : static_cast<std::uint32_t>(-(sample == std::numeric_limits<std::int32_t>::min()
                                                          ? std::numeric_limits<std::int32_t>::max()
                                                          : sample));
}

std::int32_t signExtend24(const std::uint32_t raw24) {
    return (raw24 & 0x00800000U) != 0U ? static_cast<std::int32_t>(raw24 | 0xFF000000U)
                                       : static_cast<std::int32_t>(raw24);
}

std::uint16_t magnitudeToPermille(std::uint32_t magnitude) {
    if (magnitude > kAudioFullScale24) {
        magnitude = kAudioFullScale24;
    }
    return static_cast<std::uint16_t>((magnitude * 1000U + (kAudioFullScale24 / 2U)) / kAudioFullScale24);
}

audio::RxDebugInfo buildRxDebugInfo(const std::int32_t* const samples, const std::size_t bytesRead) {
    const std::size_t sampleCount = bytesRead / sizeof(samples[0]);
    audio::RxDebugInfo debugInfo {};
    debugInfo.bytesRead = bytesRead;

    std::uint32_t peakLeftAligned = 0;
    std::uint32_t peakLsb24 = 0;

    for (std::size_t index = 0; index < sampleCount; ++index) {
        const std::uint32_t rawWord = static_cast<std::uint32_t>(samples[index]);
        if (index < debugInfo.firstWords.size()) {
            debugInfo.firstWords[index] = rawWord;
        }
        if (rawWord != 0U) {
            debugInfo.nonZeroWordCount += 1;
        }

        // With 24-bit data in 32-bit slots and the ESP-IDF standard-slot helper
        // on ESP32-S3, the valid signed sample is left-aligned in each 32-bit
        // word. Shift it back down before measuring amplitude.
        const std::int32_t sample24 = samples[index] >> 8;
        const std::uint32_t leftAlignedMagnitude = absoluteSampleMagnitude(sample24);
        if (leftAlignedMagnitude > peakLeftAligned) {
            peakLeftAligned = leftAlignedMagnitude;
        }

        const std::int32_t lsb24Sample = signExtend24(rawWord & 0x00FFFFFFU);
        const std::uint32_t lsb24Magnitude = absoluteSampleMagnitude(lsb24Sample);
        if (lsb24Magnitude > peakLsb24) {
            peakLsb24 = lsb24Magnitude;
        }
    }

    debugInfo.peakLeftAlignedPermille = magnitudeToPermille(peakLeftAligned);
    debugInfo.peakLsb24Permille = magnitudeToPermille(peakLsb24);
    return debugInfo;
}

}  // namespace

namespace audio {

bool AudioI2s::start() {
    if (running_) {
        return true;
    }

    const esp_err_t initErr = ensureChannelsReady();
    if (initErr != ESP_OK) {
        destroyChannels();
        return false;
    }

    clearTransferBuffer();

    size_t bytesLoaded = 0;
    const esp_err_t preloadErr =
        i2s_channel_preload_data(txHandle_, transferBuffer_.data(), sizeof(transferBuffer_), &bytesLoaded);
    if (logI2sError("I2S preload", preloadErr) != ESP_OK) {
        destroyChannels();
        return false;
    }

    const esp_err_t txEnableErr = i2s_channel_enable(txHandle_);
    if (logI2sError("I2S TX enable", txEnableErr) != ESP_OK) {
        destroyChannels();
        return false;
    }

    const esp_err_t rxEnableErr = i2s_channel_enable(rxHandle_);
    if (logI2sError("I2S RX enable", rxEnableErr) != ESP_OK) {
        (void)i2s_channel_disable(txHandle_);
        destroyChannels();
        return false;
    }

    running_ = true;
    ESP_LOGI(TAG,
             "Started Pmod I2S2 passthrough: %u Hz stereo, %u-bit samples in %u-bit slots, DMA %ux%u frames (%u bytes)",
             config::kAudioSampleRateHz,
             config::kAudioSampleBits,
             config::kAudioSlotBits,
             config::kAudioDmaDescriptorCount,
             config::kAudioDmaFrameCount,
             static_cast<unsigned>(config::kAudioDmaRingBytes));
    return true;
}

void AudioI2s::stop() {
    if (running_) {
        const esp_err_t rxDisableErr = i2s_channel_disable(rxHandle_);
        if (rxDisableErr != ESP_OK && rxDisableErr != ESP_ERR_INVALID_STATE) {
            ESP_LOGW(TAG, "I2S RX disable failed: %s", esp_err_to_name(rxDisableErr));
        }

        const esp_err_t txDisableErr = i2s_channel_disable(txHandle_);
        if (txDisableErr != ESP_OK && txDisableErr != ESP_ERR_INVALID_STATE) {
            ESP_LOGW(TAG, "I2S TX disable failed: %s", esp_err_to_name(txDisableErr));
        }

        running_ = false;
    }

    destroyChannels();
    clearTransferBuffer();
}

bool AudioI2s::isRunning() const {
    return running_;
}

esp_err_t AudioI2s::passthroughBlock(std::size_t* const bytesTransferred,
                                     std::uint16_t* const rxPeakPermille,
                                     const std::int32_t* const txOverrideSamples,
                                     RxDebugInfo* const rxDebugInfo) {
    if (bytesTransferred != nullptr) {
        *bytesTransferred = 0;
    }
    if (rxPeakPermille != nullptr) {
        *rxPeakPermille = 0;
    }
    if (rxDebugInfo != nullptr) {
        *rxDebugInfo = RxDebugInfo {};
    }

    if (!running_ || txHandle_ == nullptr || rxHandle_ == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }

    std::size_t bytesRead = 0;
    const esp_err_t readErr = i2s_channel_read(rxHandle_,
                                               transferBuffer_.data(),
                                               sizeof(transferBuffer_),
                                               &bytesRead,
                                               config::kAudioTransferTimeoutMs);
    if (readErr != ESP_OK) {
        return readErr;
    }
    if (bytesRead == 0) {
        return ESP_ERR_TIMEOUT;
    }

    if (rxPeakPermille != nullptr || rxDebugInfo != nullptr) {
        const RxDebugInfo debugInfo = buildRxDebugInfo(transferBuffer_.data(), bytesRead);
        if (rxPeakPermille != nullptr) {
            *rxPeakPermille = debugInfo.peakLeftAlignedPermille;
        }
        if (rxDebugInfo != nullptr) {
            *rxDebugInfo = debugInfo;
        }
    }

    std::size_t totalBytesWritten = 0;
    const std::int32_t* const txSamples = txOverrideSamples != nullptr ? txOverrideSamples : transferBuffer_.data();
    const auto* const transferBytes = reinterpret_cast<const std::uint8_t*>(txSamples);
    while (totalBytesWritten < bytesRead) {
        std::size_t bytesWritten = 0;
        const esp_err_t writeErr = i2s_channel_write(txHandle_,
                                                     transferBytes + totalBytesWritten,
                                                     bytesRead - totalBytesWritten,
                                                     &bytesWritten,
                                                     config::kAudioTransferTimeoutMs);
        if (writeErr != ESP_OK) {
            return writeErr;
        }
        if (bytesWritten == 0) {
            return ESP_ERR_TIMEOUT;
        }
        totalBytesWritten += bytesWritten;
    }

    if (bytesTransferred != nullptr) {
        *bytesTransferred = totalBytesWritten;
    }
    return ESP_OK;
}

esp_err_t AudioI2s::ensureChannelsReady() {
    if (txHandle_ != nullptr && rxHandle_ != nullptr) {
        return ESP_OK;
    }

    i2s_chan_config_t channelConfig = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    channelConfig.dma_desc_num = config::kAudioDmaDescriptorCount;
    channelConfig.dma_frame_num = config::kAudioDmaFrameCount;
    channelConfig.auto_clear_after_cb = false;
    channelConfig.auto_clear_before_cb = false;

    const esp_err_t newChannelErr = i2s_new_channel(&channelConfig, &txHandle_, &rxHandle_);
    if (logI2sError("I2S channel allocation", newChannelErr) != ESP_OK) {
        destroyChannels();
        return newChannelErr;
    }

    i2s_std_config_t standardConfig {};
    standardConfig.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(config::kAudioSampleRateHz);
    standardConfig.slot_cfg =
        I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_24BIT, I2S_SLOT_MODE_STEREO);
    standardConfig.gpio_cfg.mclk = board::kI2S0Mclk;
    standardConfig.gpio_cfg.bclk = board::kI2S0Bclk;
    standardConfig.gpio_cfg.ws = board::kI2S0Ws;
    standardConfig.gpio_cfg.dout = board::kI2S0Dout;
    standardConfig.gpio_cfg.din = board::kI2S0Din;
    standardConfig.gpio_cfg.invert_flags.mclk_inv = 0;
    standardConfig.gpio_cfg.invert_flags.bclk_inv = 0;
    standardConfig.gpio_cfg.invert_flags.ws_inv = 0;
    // The Philips helper defaults ws_width to the data width. For this bring-up
    // we want 24-bit samples packed into 32-bit slots, so we must also widen WS
    // to a full 32-bit half-frame; otherwise LRCK duty no longer matches the
    // 64-bit stereo frame expected by the Pmod codecs.
    standardConfig.slot_cfg.ws_width = config::kAudioSlotBits;
    standardConfig.slot_cfg.slot_bit_width = I2S_SLOT_BIT_WIDTH_32BIT;
    // With 32-bit stereo slots, BCLK is 64 Fs. Using 256 Fs MCLK keeps that
    // relationship integral while lowering the external MCLK rate from
    // 18.432 MHz to 12.288 MHz, which is friendlier for jumper-wire bring-up.
    standardConfig.clk_cfg.mclk_multiple = kAudioMclkMultiple;

    const esp_err_t txInitErr = i2s_channel_init_std_mode(txHandle_, &standardConfig);
    if (logI2sError("I2S TX standard-mode init", txInitErr) != ESP_OK) {
        destroyChannels();
        return txInitErr;
    }

    const esp_err_t rxInitErr = i2s_channel_init_std_mode(rxHandle_, &standardConfig);
    if (logI2sError("I2S RX standard-mode init", rxInitErr) != ESP_OK) {
        destroyChannels();
        return rxInitErr;
    }

    ESP_LOGI(TAG,
             "Configured I2S0 for Pmod I2S2 slave-mode clocks on GPIO MCLK=%d BCLK=%d WS=%d DIN=%d DOUT=%d"
             " (MCLK=%uxFs, BCLK=%uxFs, WS high=%u BCLKs)",
             static_cast<int>(board::kI2S0Mclk),
             static_cast<int>(board::kI2S0Bclk),
             static_cast<int>(board::kI2S0Ws),
             static_cast<int>(board::kI2S0Din),
             static_cast<int>(board::kI2S0Dout),
             static_cast<unsigned>(kAudioMclkMultiple),
             static_cast<unsigned>(config::kAudioChannelCount * config::kAudioSlotBits),
             static_cast<unsigned>(standardConfig.slot_cfg.ws_width));
    return ESP_OK;
}

void AudioI2s::destroyChannels() {
    if (rxHandle_ != nullptr) {
        const esp_err_t rxDeleteErr = i2s_del_channel(rxHandle_);
        if (rxDeleteErr != ESP_OK) {
            ESP_LOGW(TAG, "I2S RX delete failed: %s", esp_err_to_name(rxDeleteErr));
        }
        rxHandle_ = nullptr;
    }

    if (txHandle_ != nullptr) {
        const esp_err_t txDeleteErr = i2s_del_channel(txHandle_);
        if (txDeleteErr != ESP_OK) {
            ESP_LOGW(TAG, "I2S TX delete failed: %s", esp_err_to_name(txDeleteErr));
        }
        txHandle_ = nullptr;
    }
}

void AudioI2s::clearTransferBuffer() {
    transferBuffer_.fill(0);
}

}  // namespace audio
