#include "display/Display.h"

#include <algorithm>
#include <cstddef>

#include "board_pins.h"
#include "driver/gpio.h"
#include "driver/spi_common.h"
#include "driver/spi_master.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_lcd_ili9341.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace {

constexpr const char* TAG = "Display";

constexpr spi_host_device_t kDisplaySpiHost = SPI2_HOST;
constexpr int kPanelNativeWidth = 240;
constexpr int kPanelNativeHeight = 320;
constexpr int kDisplayWidth = board::display::kSwapXY ? kPanelNativeHeight : kPanelNativeWidth;
constexpr int kDisplayHeight = board::display::kSwapXY ? kPanelNativeWidth : kPanelNativeHeight;
constexpr int kDisplayMaxTransferLines = 40;
constexpr unsigned int kDisplayPixelClockHz = 40 * 1000 * 1000;
constexpr int kDisplayCommandBits = 8;
constexpr int kDisplayParameterBits = 8;
constexpr std::size_t kDisplayTransferQueueDepth = 4;
constexpr TickType_t kTestPatternDelayTicks = pdMS_TO_TICKS(300);
constexpr lcd_rgb_element_order_t kDisplayColorOrder = LCD_RGB_ELEMENT_ORDER_BGR;

struct ColorStep {
    const char* name;
    uint16_t color565;
};

constexpr ColorStep kBringUpColors[] = {
    {"red", 0xF800},
    {"green", 0x07E0},
    {"blue", 0x001F},
    {"black", 0x0000},
};

constexpr std::size_t kBringUpColorCount = sizeof(kBringUpColors) / sizeof(kBringUpColors[0]);

bool isConfiguredPin(const int gpioNum) {
    return gpioNum >= 0;
}

uint16_t encodeColor565(const uint16_t color565) {
    return static_cast<uint16_t>(SPI_SWAP_DATA_TX(color565, 16));
}

}  // namespace

bool Display::init() {
    if (initialized_) {
        return true;
    }

    if (!configureBacklight()) {
        return false;
    }
    setBacklight(false);

    spi_bus_config_t busConfig {};
    busConfig.sclk_io_num = board::display::kSpiClock;
    busConfig.mosi_io_num = board::display::kSpiMosi;
    busConfig.miso_io_num = -1;
    busConfig.quadwp_io_num = -1;
    busConfig.quadhd_io_num = -1;
    busConfig.max_transfer_sz =
        std::max(kDisplayWidth, kDisplayHeight) * kDisplayMaxTransferLines * sizeof(uint16_t);

    esp_err_t err = spi_bus_initialize(kDisplaySpiHost, &busConfig, SPI_DMA_CH_AUTO);
    if (err == ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "SPI host already initialized, reusing existing bus");
    } else if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_initialize failed: %s", esp_err_to_name(err));
        return false;
    }

    esp_lcd_panel_io_spi_config_t ioConfig {};
    ioConfig.cs_gpio_num = board::display::kChipSelect;
    ioConfig.dc_gpio_num = board::display::kDataCommand;
    ioConfig.spi_mode = 0;
    ioConfig.pclk_hz = kDisplayPixelClockHz;
    ioConfig.trans_queue_depth = kDisplayTransferQueueDepth;
    ioConfig.on_color_trans_done = &Display::onColorTransferDone;
    ioConfig.user_ctx = this;
    ioConfig.lcd_cmd_bits = kDisplayCommandBits;
    ioConfig.lcd_param_bits = kDisplayParameterBits;

    err = esp_lcd_new_panel_io_spi(static_cast<esp_lcd_spi_bus_handle_t>(kDisplaySpiHost),
                                   &ioConfig,
                                   &ioHandle_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_lcd_new_panel_io_spi failed: %s", esp_err_to_name(err));
        return false;
    }

    esp_lcd_panel_dev_config_t panelConfig {};
    panelConfig.reset_gpio_num = board::display::kReset;
    panelConfig.rgb_ele_order = kDisplayColorOrder;
    panelConfig.bits_per_pixel = 16;

    err = esp_lcd_new_panel_ili9341(ioHandle_, &panelConfig, &panelHandle_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_lcd_new_panel_ili9341 failed: %s", esp_err_to_name(err));
        return false;
    }

    err = esp_lcd_panel_reset(panelHandle_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_lcd_panel_reset failed: %s", esp_err_to_name(err));
        return false;
    }

    err = esp_lcd_panel_init(panelHandle_);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_lcd_panel_init failed: %s", esp_err_to_name(err));
        return false;
    }

    err = esp_lcd_panel_swap_xy(panelHandle_, board::display::kSwapXY);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_lcd_panel_swap_xy failed: %s", esp_err_to_name(err));
        return false;
    }

    err = esp_lcd_panel_mirror(panelHandle_, board::display::kMirrorX, board::display::kMirrorY);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_lcd_panel_mirror failed: %s", esp_err_to_name(err));
        return false;
    }

    err = esp_lcd_panel_disp_on_off(panelHandle_, false);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_lcd_panel_disp_on_off failed: %s", esp_err_to_name(err));
        return false;
    }

    if (!allocateLineBuffer()) {
        return false;
    }

    initialized_ = true;
    enabled_ = false;
    setBacklight(false);
    ESP_LOGI(TAG,
             "ILI9341 SPI panel initialized in dark/disabled state (pclk=%u Hz)",
             kDisplayPixelClockHz);
    return true;
}

bool Display::setEnabled(const bool enabled) {
    if (!initialized_) {
        ESP_LOGE(TAG, "setEnabled called before init");
        return false;
    }

    if (enabled_ == enabled) {
        return true;
    }

    esp_err_t err = ESP_OK;
    if (enabled) {
        err = esp_lcd_panel_disp_on_off(panelHandle_, true);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "esp_lcd_panel_disp_on_off(1) failed: %s", esp_err_to_name(err));
            return false;
        }
        setBacklight(true);
    } else {
        setBacklight(false);
        err = esp_lcd_panel_disp_on_off(panelHandle_, false);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "esp_lcd_panel_disp_on_off(0) failed: %s", esp_err_to_name(err));
            return false;
        }
    }
    enabled_ = enabled;
    ESP_LOGI(TAG, "Display %s", enabled ? "enabled" : "disabled");
    return true;
}

bool Display::setBrightness(const uint8_t brightnessPercent) {
    if (!initialized_) {
        ESP_LOGE(TAG, "setBrightness called before init");
        return false;
    }

    const uint8_t clampedBrightness = std::min<uint8_t>(brightnessPercent, 100U);
    if (brightnessPercent_ == clampedBrightness) {
        return true;
    }

    brightnessPercent_ = clampedBrightness;
    applyBacklightLevel();
    return true;
}

bool Display::fillColor(const uint16_t color565) {
    if (!initialized_) {
        ESP_LOGE(TAG, "fillColor called before init");
        return false;
    }

    if (!allocateLineBuffer()) {
        return false;
    }

    std::fill_n(lineBuffer_, kDisplayWidth, encodeColor565(color565));

    for (int row = 0; row < kDisplayHeight; ++row) {
        const esp_err_t err =
            esp_lcd_panel_draw_bitmap(panelHandle_, 0, row, kDisplayWidth, row + 1, lineBuffer_);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "esp_lcd_panel_draw_bitmap failed at row %d: %s", row, esp_err_to_name(err));
            return false;
        }
    }

    return flushPendingTransfers();
}

bool Display::runTestPattern() {
    if (!initialized_ && !init()) {
        return false;
    }

    for (std::size_t index = 0; index < kBringUpColorCount; ++index) {
        const ColorStep& step = kBringUpColors[index];
        ESP_LOGI(TAG, "Display test fill -> %s", step.name);
        if (!fillColor(step.color565)) {
            return false;
        }

        if ((index + 1U) < kBringUpColorCount) {
            vTaskDelay(kTestPatternDelayTicks);
        }
    }

    return true;
}

bool Display::drawBitmap(const int x1, const int y1, const int x2, const int y2, const void* pixels) {
    if (!submitBitmap(x1, y1, x2, y2, pixels, false)) {
        return false;
    }

    return flushPendingTransfers();
}

bool Display::queueBitmap(const int x1, const int y1, const int x2, const int y2, const void* pixels) {
    return submitBitmap(x1, y1, x2, y2, pixels, true);
}

void Display::setTransferDoneCallback(const TransferDoneCallback callback, void* const userContext) {
    transferDoneCallback_ = callback;
    transferDoneUserContext_ = userContext;
}

bool Display::onColorTransferDone(esp_lcd_panel_io_handle_t /*panelIo*/,
                                  esp_lcd_panel_io_event_data_t* /*eventData*/,
                                  void* const userContext) {
    auto* self = static_cast<Display*>(userContext);
    if (self == nullptr || !self->asyncTransferPending_) {
        return false;
    }

    self->asyncTransferPending_ = false;
    if (self->transferDoneCallback_ == nullptr) {
        return false;
    }

    return self->transferDoneCallback_(self->transferDoneUserContext_);
}

bool Display::submitBitmap(const int x1,
                           const int y1,
                           const int x2,
                           const int y2,
                           const void* const pixels,
                           const bool notifyTransferDone) {
    if (!initialized_) {
        ESP_LOGE(TAG, "drawBitmap called before init");
        return false;
    }
    if (pixels == nullptr) {
        ESP_LOGE(TAG, "drawBitmap called with null pixel data");
        return false;
    }
    if (x1 < 0 || y1 < 0 || x2 > kDisplayWidth || y2 > kDisplayHeight || x1 >= x2 || y1 >= y2) {
        ESP_LOGE(TAG, "drawBitmap bounds invalid: (%d,%d)-(%d,%d)", x1, y1, x2, y2);
        return false;
    }

    asyncTransferPending_ = notifyTransferDone;
    const esp_err_t err = esp_lcd_panel_draw_bitmap(panelHandle_, x1, y1, x2, y2, pixels);
    if (err != ESP_OK) {
        asyncTransferPending_ = false;
        ESP_LOGE(TAG, "esp_lcd_panel_draw_bitmap failed: %s", esp_err_to_name(err));
        return false;
    }

    return true;
}

void* Display::allocateDmaBuffer(const std::size_t bytes) const {
    if (!initialized_) {
        ESP_LOGE(TAG, "allocateDmaBuffer called before init");
        return nullptr;
    }

    void* buffer = spi_bus_dma_memory_alloc(kDisplaySpiHost, bytes, 0);
    if (buffer == nullptr) {
        ESP_LOGE(TAG, "Failed to allocate %u bytes of SPI DMA memory",
                 static_cast<unsigned>(bytes));
    }

    return buffer;
}

int Display::width() const {
    return kDisplayWidth;
}

int Display::height() const {
    return kDisplayHeight;
}

bool Display::enabled() const {
    return enabled_;
}

uint8_t Display::brightness() const {
    return brightnessPercent_;
}

bool Display::configureBacklight() {
    int backlightPin = board::display::kBacklight;
    if (!isConfiguredPin(backlightPin)) {
        ESP_LOGI(TAG, "Display backlight pin not configured, leaving backlight control disabled");
        return true;
    }

    gpio_config_t backlightConfig {};
    backlightConfig.mode = GPIO_MODE_OUTPUT;
    backlightConfig.pin_bit_mask = 1ULL << static_cast<unsigned>(backlightPin);

    const esp_err_t err = gpio_config(&backlightConfig);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "gpio_config for backlight failed: %s", esp_err_to_name(err));
        return false;
    }

    backlightConfigured_ = true;
    return true;
}

bool Display::allocateLineBuffer() {
    if (lineBuffer_ != nullptr) {
        return true;
    }

    lineBuffer_ = static_cast<uint16_t*>(
        heap_caps_malloc(kDisplayWidth * sizeof(uint16_t), MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
    if (lineBuffer_ == nullptr) {
        ESP_LOGE(TAG, "Failed to allocate DMA-capable display line buffer");
        return false;
    }

    return true;
}

bool Display::flushPendingTransfers() {
    if (ioHandle_ == nullptr) {
        ESP_LOGE(TAG, "Display IO handle not initialized");
        return false;
    }

    const esp_err_t err = esp_lcd_panel_io_tx_param(ioHandle_, -1, nullptr, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to flush queued LCD transfers: %s", esp_err_to_name(err));
        return false;
    }

    return true;
}

void Display::setBacklight(const bool enabled) {
    if (!isConfiguredPin(board::display::kBacklight)) {
        return;
    }

    enabled_ = enabled;
    applyBacklightLevel();
}

void Display::applyBacklightLevel() {
    if (!backlightConfigured_) {
        return;
    }

    // `brightnessPercent_` is currently persisted UI state, not true analog
    // dimming. This hardware revision uses the TFT backlight as on/off only
    // because PWM on the breakout `Lite` pin caused visible display corruption
    // during bring-up.
    const bool backlightOn = enabled_ && brightnessPercent_ > 0;
    const int level =
        backlightOn ? board::display::kBacklightOnLevel : (board::display::kBacklightOnLevel == 0 ? 1 : 0);
    gpio_set_level(static_cast<gpio_num_t>(board::display::kBacklight), level);
}
