#pragma once

#include <cstddef>
#include <cstdint>

#include "config.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_types.h"

class Display {
public:
    using TransferDoneCallback = bool (*)(void* userContext);

    bool init();
    bool setEnabled(bool enabled);
    bool setBrightness(uint8_t brightnessPercent);
    bool fillColor(uint16_t color565);
    bool runTestPattern();
    bool drawBitmap(int x1, int y1, int x2, int y2, const void* pixels);
    bool queueBitmap(int x1, int y1, int x2, int y2, const void* pixels);
    void* allocateDmaBuffer(std::size_t bytes) const;
    void setTransferDoneCallback(TransferDoneCallback callback, void* userContext);
    [[nodiscard]] int width() const;
    [[nodiscard]] int height() const;
    [[nodiscard]] bool enabled() const;
    [[nodiscard]] uint8_t brightness() const;

private:
    static bool onColorTransferDone(esp_lcd_panel_io_handle_t panelIo,
                                    esp_lcd_panel_io_event_data_t* eventData,
                                    void* userContext);

    bool configureBacklight();
    bool allocateLineBuffer();
    bool flushPendingTransfers();
    bool submitBitmap(int x1, int y1, int x2, int y2, const void* pixels, bool notifyTransferDone);
    void setBacklight(bool enabled);
    void applyBacklightLevel();

    esp_lcd_panel_io_handle_t ioHandle_ {nullptr};
    esp_lcd_panel_handle_t panelHandle_ {nullptr};
    uint16_t* lineBuffer_ {nullptr};
    TransferDoneCallback transferDoneCallback_ {nullptr};
    void* transferDoneUserContext_ {nullptr};
    volatile bool asyncTransferPending_ {false};
    bool initialized_ {false};
    bool enabled_ {false};
    bool backlightConfigured_ {false};
    uint8_t brightnessPercent_ {config::kDefaultScreenBrightness};
};
