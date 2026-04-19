#include "audio/EqProcessor.h"

#include <algorithm>
#include <cmath>

namespace {
constexpr float kPi = 3.14159265358979323846f;
constexpr float kTwoPi = 2.0f * kPi;
constexpr float kShelfSlope = 1.0f;
constexpr float kPeakingQ = 1.0f;
constexpr float kSampleScale = 8388608.0f;

constexpr std::array<audio::EqProcessor::BandType, config::kEqBandCount> kBandTypes = {
    audio::EqProcessor::BandType::LowShelf,
    audio::EqProcessor::BandType::Peaking,
    audio::EqProcessor::BandType::Peaking,
    audio::EqProcessor::BandType::Peaking,
    audio::EqProcessor::BandType::Peaking,
    audio::EqProcessor::BandType::Peaking,
    audio::EqProcessor::BandType::HighShelf,
};

float clampSample(const float sample) {
    return std::clamp(sample, -0.9999999f, 0.9999999f);
}

std::int32_t floatToSample24(const float sample) {
    return static_cast<std::int32_t>(std::lround(clampSample(sample) * (kSampleScale - 1.0f)));
}

float sample24ToFloat(const std::int32_t sample24) {
    return static_cast<float>(sample24) / kSampleScale;
}

}  // namespace

namespace audio {

void EqProcessor::BiquadState::reset() {
    x1 = 0.0f;
    x2 = 0.0f;
    y1 = 0.0f;
    y2 = 0.0f;
}

float EqProcessor::BiquadState::process(const float input, const BiquadCoefficients& coefficients) {
    const float output = coefficients.b0 * input + coefficients.b1 * x1 + coefficients.b2 * x2 -
                         coefficients.a1 * y1 - coefficients.a2 * y2;
    x2 = x1;
    x1 = input;
    y2 = y1;
    y1 = output;
    return output;
}

void EqProcessor::StereoBandState::reset() {
    left.reset();
    right.reset();
}

void EqProcessor::setSampleRateHz(const std::uint32_t sampleRateHz) {
    const std::uint32_t nextSampleRateHz = sampleRateHz == 0 ? config::kAudioSampleRateHz : sampleRateHz;
    if (sampleRateHz_ == nextSampleRateHz) {
        return;
    }

    sampleRateHz_ = nextSampleRateHz;
    rebuild();
    reset();
}

void EqProcessor::setEnabled(const bool enabled) {
    enabled_ = enabled;
}

void EqProcessor::setBandGainDb(const std::size_t bandIndex, const float gainDb) {
    if (bandIndex >= bandGainsDb_.size()) {
        return;
    }

    const float clampedGainDb = std::clamp(gainDb, config::kEqBandMinDb, config::kEqBandMaxDb);
    if (bandGainsDb_[bandIndex] == clampedGainDb) {
        return;
    }

    bandGainsDb_[bandIndex] = clampedGainDb;
    rebuild();
}

void EqProcessor::setBandGainsDb(const std::array<float, config::kEqBandCount>& gainsDb) {
    bool changed = false;
    for (std::size_t index = 0; index < bandGainsDb_.size(); ++index) {
        const float clampedGainDb = std::clamp(gainsDb[index], config::kEqBandMinDb, config::kEqBandMaxDb);
        if (bandGainsDb_[index] != clampedGainDb) {
            bandGainsDb_[index] = clampedGainDb;
            changed = true;
        }
    }

    if (changed) {
        rebuild();
    }
}

void EqProcessor::reset() {
    for (StereoBandState& state : bandStates_) {
        state.reset();
    }
}

bool EqProcessor::enabled() const {
    return enabled_;
}

const std::array<float, config::kEqBandCount>& EqProcessor::bandGainsDb() const {
    return bandGainsDb_;
}

void EqProcessor::processInterleaved(std::int32_t* const samples24, const std::size_t frameCount) {
    if (!enabled_ || samples24 == nullptr || frameCount == 0) {
        return;
    }

    for (std::size_t frameIndex = 0; frameIndex < frameCount; ++frameIndex) {
        float left = sample24ToFloat(samples24[frameIndex * config::kAudioChannelCount]) * preampLinear_;
        float right = sample24ToFloat(samples24[(frameIndex * config::kAudioChannelCount) + 1U]) * preampLinear_;

        for (std::size_t bandIndex = 0; bandIndex < bandStates_.size(); ++bandIndex) {
            left = bandStates_[bandIndex].left.process(left, coefficients_[bandIndex]);
            right = bandStates_[bandIndex].right.process(right, coefficients_[bandIndex]);
        }

        samples24[frameIndex * config::kAudioChannelCount] = floatToSample24(left);
        samples24[(frameIndex * config::kAudioChannelCount) + 1U] = floatToSample24(right);
    }
}

void EqProcessor::rebuild() {
    float maxPositiveGainDb = 0.0f;
    for (const float gainDb : bandGainsDb_) {
        maxPositiveGainDb = std::max(maxPositiveGainDb, gainDb);
    }
    preampLinear_ = std::pow(10.0f, -maxPositiveGainDb / 20.0f);

    for (std::size_t index = 0; index < coefficients_.size(); ++index) {
        const float gainDb = bandGainsDb_[index];
        if (std::fabs(gainDb) < 0.01f) {
            coefficients_[index] = makeBypass();
            continue;
        }

        switch (kBandTypes[index]) {
            case BandType::LowShelf:
                coefficients_[index] = makeLowShelf(static_cast<float>(sampleRateHz_),
                                                    kBandFrequenciesHz[index],
                                                    kShelfSlope,
                                                    gainDb);
                break;
            case BandType::HighShelf:
                coefficients_[index] = makeHighShelf(static_cast<float>(sampleRateHz_),
                                                     kBandFrequenciesHz[index],
                                                     kShelfSlope,
                                                     gainDb);
                break;
            case BandType::Peaking:
            default:
                coefficients_[index] =
                    makePeaking(static_cast<float>(sampleRateHz_), kBandFrequenciesHz[index], kPeakingQ, gainDb);
                break;
        }
    }
}

EqProcessor::BiquadCoefficients EqProcessor::makeBypass() {
    return {};
}

EqProcessor::BiquadCoefficients EqProcessor::makePeaking(const float sampleRateHz,
                                                         const float frequencyHz,
                                                         const float q,
                                                         const float gainDb) {
    const float a = std::pow(10.0f, gainDb / 40.0f);
    const float w0 = kTwoPi * frequencyHz / sampleRateHz;
    const float alpha = std::sin(w0) / (2.0f * q);
    const float cosW0 = std::cos(w0);

    const float b0 = 1.0f + alpha * a;
    const float b1 = -2.0f * cosW0;
    const float b2 = 1.0f - alpha * a;
    const float a0 = 1.0f + alpha / a;
    const float a1 = -2.0f * cosW0;
    const float a2 = 1.0f - alpha / a;

    return {
        b0 / a0,
        b1 / a0,
        b2 / a0,
        a1 / a0,
        a2 / a0,
    };
}

EqProcessor::BiquadCoefficients EqProcessor::makeLowShelf(const float sampleRateHz,
                                                          const float frequencyHz,
                                                          const float slope,
                                                          const float gainDb) {
    const float a = std::pow(10.0f, gainDb / 40.0f);
    const float w0 = kTwoPi * frequencyHz / sampleRateHz;
    const float cosW0 = std::cos(w0);
    const float sinW0 = std::sin(w0);
    const float alpha =
        sinW0 / 2.0f * std::sqrt((a + (1.0f / a)) * ((1.0f / slope) - 1.0f) + 2.0f);
    const float twoSqrtAAlpha = 2.0f * std::sqrt(a) * alpha;

    const float b0 = a * ((a + 1.0f) - (a - 1.0f) * cosW0 + twoSqrtAAlpha);
    const float b1 = 2.0f * a * ((a - 1.0f) - (a + 1.0f) * cosW0);
    const float b2 = a * ((a + 1.0f) - (a - 1.0f) * cosW0 - twoSqrtAAlpha);
    const float a0 = (a + 1.0f) + (a - 1.0f) * cosW0 + twoSqrtAAlpha;
    const float a1 = -2.0f * ((a - 1.0f) + (a + 1.0f) * cosW0);
    const float a2 = (a + 1.0f) + (a - 1.0f) * cosW0 - twoSqrtAAlpha;

    return {
        b0 / a0,
        b1 / a0,
        b2 / a0,
        a1 / a0,
        a2 / a0,
    };
}

EqProcessor::BiquadCoefficients EqProcessor::makeHighShelf(const float sampleRateHz,
                                                           const float frequencyHz,
                                                           const float slope,
                                                           const float gainDb) {
    const float a = std::pow(10.0f, gainDb / 40.0f);
    const float w0 = kTwoPi * frequencyHz / sampleRateHz;
    const float cosW0 = std::cos(w0);
    const float sinW0 = std::sin(w0);
    const float alpha =
        sinW0 / 2.0f * std::sqrt((a + (1.0f / a)) * ((1.0f / slope) - 1.0f) + 2.0f);
    const float twoSqrtAAlpha = 2.0f * std::sqrt(a) * alpha;

    const float b0 = a * ((a + 1.0f) + (a - 1.0f) * cosW0 + twoSqrtAAlpha);
    const float b1 = -2.0f * a * ((a - 1.0f) + (a + 1.0f) * cosW0);
    const float b2 = a * ((a + 1.0f) + (a - 1.0f) * cosW0 - twoSqrtAAlpha);
    const float a0 = (a + 1.0f) - (a - 1.0f) * cosW0 + twoSqrtAAlpha;
    const float a1 = 2.0f * ((a - 1.0f) - (a + 1.0f) * cosW0);
    const float a2 = (a + 1.0f) - (a - 1.0f) * cosW0 - twoSqrtAAlpha;

    return {
        b0 / a0,
        b1 / a0,
        b2 / a0,
        a1 / a0,
        a2 / a0,
    };
}

}  // namespace audio
