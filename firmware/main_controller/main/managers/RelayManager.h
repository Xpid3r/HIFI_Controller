#pragma once

#include "driver/gpio.h"

class RelayManager {
public:
    bool init();
    void setAllSafe();
    void setSpeakerMute(bool enabled);
    void setAmpEnabled(bool enabled);
    void setInrushEnabled(bool enabled);
    void setBtPowerEnabled(bool enabled);
    void setFanEnabled(bool enabled);

    [[nodiscard]] bool speakerMuted() const;
    [[nodiscard]] bool ampEnabled() const;
    [[nodiscard]] bool inrushEnabled() const;
    [[nodiscard]] bool btPowerEnabled() const;
    [[nodiscard]] bool fanEnabled() const;

private:
    void configurePin(gpio_num_t pin) const;
    void writeRelay(gpio_num_t pin, bool enabled) const;

    bool speakerMuted_ {true};
    bool ampEnabled_ {false};
    bool inrushEnabled_ {false};
    bool btPowerEnabled_ {false};
    bool fanEnabled_ {false};
};
