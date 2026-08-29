#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

#include "driver/spi_master.h"
#include "esp_err.h"
#include "esp_lcd_types.h"

namespace status_color {
constexpr uint16_t kBlack = 0x0000;
constexpr uint16_t kWhite = 0xFFFF;
constexpr uint16_t kRed = 0xF800;
constexpr uint16_t kGreen = 0x07E0;
constexpr uint16_t kBlue = 0x001F;
constexpr uint16_t kCyan = 0x07FF;
constexpr uint16_t kYellow = 0xFFE0;
constexpr uint16_t kDarkBlue = 0x0010;
}  // namespace status_color

struct StatusLcdConfig {
    spi_host_device_t spi_host;
    int pin_sck;
    int pin_mosi;
    int pin_cs;
    int pin_dc;
    int pin_rst = -1;
    uint16_t width = 240;
    uint16_t height = 240;
    uint32_t pclk_hz = 40 * 1000 * 1000;
    bool invert_color = true;
    bool bgr = false;
    bool mirror_x = false;
    bool mirror_y = false;
    bool swap_xy = false;
    int gap_x = 0;
    int gap_y = 0;
};

// Small framebuffer-backed ST7789 status display. The framebuffer lives in
// PSRAM and Flush() copies it through one internal DMA stripe.
class StatusLcd {
public:
    StatusLcd() = default;
    ~StatusLcd();

    StatusLcd(const StatusLcd&) = delete;
    StatusLcd& operator=(const StatusLcd&) = delete;

    esp_err_t Init(const StatusLcdConfig& cfg);
    esp_err_t Flush();
    esp_err_t FlushRows(uint16_t y, uint16_t height);
    esp_err_t DrawRgb565Bitmap(uint16_t x, uint16_t y, uint16_t width,
                               uint16_t height, const void* pixels);
    bool Ready() const { return panel_ != nullptr && frame_ != nullptr; }

    void Clear(uint16_t color);
    void FillRect(int x, int y, int width, int height, uint16_t color);
    void DrawText(int x, int y, const char* text, int scale, uint16_t color);
    void DrawMonoGlyph16(int x, int y, const uint8_t* glyph, int size_px,
                         uint16_t color);

    // Called by the ESP LCD transfer-done callback.
    bool NotifyDoneFromIsr();

private:
    static const uint8_t* Glyph(char c);
    bool WaitDone(uint32_t target, uint32_t timeout_ms);
    void SetPixel(int x, int y, uint16_t color);

    StatusLcdConfig cfg_ = {};
    esp_lcd_panel_io_handle_t io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;
    void* tx_sem_ = nullptr;  // SemaphoreHandle_t
    uint8_t* frame_ = nullptr;
    uint8_t* stripe_ = nullptr;
    size_t stripe_bytes_ = 0;
    std::atomic<uint32_t> done_count_{0};
};
