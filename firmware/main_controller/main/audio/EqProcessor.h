#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

#include "config.h"

namespace audio {

class EqProcessor {
public:
    static constexpr std::array<float, config::kEqBandCount> kBandFrequenciesHz = {63.0f, 160.0f, 400.0f, 1000.0f,
                                                                                    2500.0f, 6300.0f, 16000.0f};

    enum class BandType : std::uint8_t {
        LowShelf = 0,
        Peaking,
        HighShelf
    };

    void setSampleRateHz(std::uint32_t sampleRateHz);
    void setEnabled(bool enabled);
    void setBandGainDb(std::size_t bandIndex, float gainDb);
    void setBandGainsDb(const std::array<float, config::kEqBandCount>& gainsDb);
    void reset();
    [[nodiscard]] bool enabled() const;
    [[nodiscard]] const std::array<float, config::kEqBandCount>& bandGainsDb() const;
    void processInterleaved(std::int32_t* samples24, std::size_t frameCount);

private:
    struct BiquadCoefficients {
        float b0 {1.0f};
        float b1 {0.0f};
        float b2 {0.0f};
        float a1 {0.0f};
        float a2 {0.0f};
    };

    struct BiquadState {
        float x1 {0.0f};
        float x2 {0.0f};
        float y1 {0.0f};
        float y2 {0.0f};

        void reset();
        float process(float input, const BiquadCoefficients& coefficients);
    };

    struct StereoBandState {
        BiquadState left {};
        BiquadState right {};

        void reset();
    };

    void rebuild();
    static BiquadCoefficients makeBypass();
    static BiquadCoefficients makePeaking(float sampleRateHz, float frequencyHz, float q, float gainDb);
    static BiquadCoefficients makeLowShelf(float sampleRateHz, float frequencyHz, float slope, float gainDb);
    static BiquadCoefficients makeHighShelf(float sampleRateHz, float frequencyHz, float slope, float gainDb);

    std::uint32_t sampleRateHz_ {config::kAudioSampleRateHz};
    bool enabled_ {false};
    float preampLinear_ {1.0f};
    std::array<float, config::kEqBandCount> bandGainsDb_ {};
    std::array<BiquadCoefficients, config::kEqBandCount> coefficients_ {};
    std::array<StereoBandState, config::kEqBandCount> bandStates_ {};
};

}  // namespace audio
