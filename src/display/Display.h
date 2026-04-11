#pragma once

#include <cstddef>
#include <cstdint>

#include "esp_lcd_panel_io.h"
#include "esp_lcd_types.h"

class Display {
public:
    bool init();
    bool fillColor(uint16_t color565);
    bool runTestPattern();
    bool drawBitmap(int x1, int y1, int x2, int y2, const void* pixels);
    bool registerColorTransferDoneCallback(esp_lcd_panel_io_color_trans_done_cb_t callback, void* userContext);
    void* allocateDmaBuffer(std::size_t bytes) const;
    [[nodiscard]] int width() const;
    [[nodiscard]] int height() const;

private:
    bool configureBacklight();
    bool allocateLineBuffer();
    bool flushPendingTransfers();
    void setBacklight(bool enabled) const;

    esp_lcd_panel_io_handle_t ioHandle_ {nullptr};
    esp_lcd_panel_handle_t panelHandle_ {nullptr};
    uint16_t* lineBuffer_ {nullptr};
    bool initialized_ {false};
};
