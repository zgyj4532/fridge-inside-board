#include "status_lcd.h"

#include <algorithm>
#include <cctype>
#include <cstring>

#include "esp_check.h"
#include "esp_heap_caps.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

namespace {
constexpr const char* TAG = "status_lcd";
constexpr uint16_t kStripeRows = 20;

bool ColorTransferDone(esp_lcd_panel_io_handle_t,
                       esp_lcd_panel_io_event_data_t*, void* user_ctx) {
    auto* lcd = static_cast<StatusLcd*>(user_ctx);
    return lcd ? lcd->NotifyDoneFromIsr() : false;
}

// Five-column, seven-row glyphs used by the status page.
constexpr uint8_t kDigits[10][5] = {
    {0x3E, 0x51, 0x49, 0x45, 0x3E},  // 0
    {0x00, 0x42, 0x7F, 0x40, 0x00},  // 1
    {0x42, 0x61, 0x51, 0x49, 0x46},  // 2
    {0x21, 0x41, 0x45, 0x4B, 0x31},  // 3
    {0x18, 0x14, 0x12, 0x7F, 0x10},  // 4
    {0x27, 0x45, 0x45, 0x45, 0x39},  // 5
    {0x3C, 0x4A, 0x49, 0x49, 0x30},  // 6
    {0x01, 0x71, 0x09, 0x05, 0x03},  // 7
    {0x36, 0x49, 0x49, 0x49, 0x36},  // 8
    {0x06, 0x49, 0x49, 0x29, 0x1E},  // 9
};

constexpr uint8_t kLetters[26][5] = {
    {0x7E, 0x11, 0x11, 0x11, 0x7E},  // A
    {0x7F, 0x49, 0x49, 0x49, 0x36},  // B
    {0x3E, 0x41, 0x41, 0x41, 0x22},  // C
    {0x7F, 0x41, 0x41, 0x22, 0x1C},  // D
    {0x7F, 0x49, 0x49, 0x49, 0x41},  // E
    {0x7F, 0x09, 0x09, 0x09, 0x01},  // F
    {0x3E, 0x41, 0x49, 0x49, 0x7A},  // G
    {0x7F, 0x08, 0x08, 0x08, 0x7F},  // H
    {0x00, 0x41, 0x7F, 0x41, 0x00},  // I
    {0x20, 0x40, 0x41, 0x3F, 0x01},  // J
    {0x7F, 0x08, 0x14, 0x22, 0x41},  // K
    {0x7F, 0x40, 0x40, 0x40, 0x40},  // L
    {0x7F, 0x02, 0x0C, 0x02, 0x7F},  // M
    {0x7F, 0x04, 0x08, 0x10, 0x7F},  // N
    {0x3E, 0x41, 0x41, 0x41, 0x3E},  // O
    {0x7F, 0x09, 0x09, 0x09, 0x06},  // P
    {0x3E, 0x41, 0x51, 0x21, 0x5E},  // Q
    {0x7F, 0x09, 0x19, 0x29, 0x46},  // R
    {0x46, 0x49, 0x49, 0x49, 0x31},  // S
    {0x01, 0x01, 0x7F, 0x01, 0x01},  // T
    {0x3F, 0x40, 0x40, 0x40, 0x3F},  // U
    {0x1F, 0x20, 0x40, 0x20, 0x1F},  // V
    {0x3F, 0x40, 0x38, 0x40, 0x3F},  // W
    {0x63, 0x14, 0x08, 0x14, 0x63},  // X
    {0x07, 0x08, 0x70, 0x08, 0x07},  // Y
    {0x61, 0x51, 0x49, 0x45, 0x43},  // Z
};

constexpr uint8_t kSpace[5] = {};
constexpr uint8_t kDash[5] = {0x08, 0x08, 0x08, 0x08, 0x08};
constexpr uint8_t kDot[5] = {0x00, 0x60, 0x60, 0x00, 0x00};
constexpr uint8_t kColon[5] = {0x00, 0x36, 0x36, 0x00, 0x00};
constexpr uint8_t kPercent[5] = {0x62, 0x64, 0x08, 0x13, 0x23};
constexpr uint8_t kBang[5] = {0x00, 0x00, 0x5F, 0x00, 0x00};
constexpr uint8_t kUnknown[5] = {0x02, 0x01, 0x51, 0x09, 0x06};
}  // namespace

StatusLcd::~StatusLcd() {
    if (stripe_) heap_caps_free(stripe_);
    if (frame_) heap_caps_free(frame_);
    if (panel_) esp_lcd_panel_del(panel_);
    if (io_) esp_lcd_panel_io_del(io_);
    if (tx_sem_) vSemaphoreDelete(static_cast<SemaphoreHandle_t>(tx_sem_));
}

bool StatusLcd::NotifyDoneFromIsr() {
    done_count_.fetch_add(1, std::memory_order_release);
    auto sem = static_cast<SemaphoreHandle_t>(tx_sem_);
    if (!sem) return false;
    BaseType_t high_priority_woken = pdFALSE;
    xSemaphoreGiveFromISR(sem, &high_priority_woken);
    return high_priority_woken == pdTRUE;
}

bool StatusLcd::WaitDone(uint32_t target, uint32_t timeout_ms) {
    auto sem = static_cast<SemaphoreHandle_t>(tx_sem_);
    const TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms);
    while (done_count_.load(std::memory_order_acquire) < target) {
        const TickType_t now = xTaskGetTickCount();
        if (now >= deadline) return false;
        (void)xSemaphoreTake(sem, deadline - now);
    }
    return true;
}

esp_err_t StatusLcd::Init(const StatusLcdConfig& cfg) {
    cfg_ = cfg;
    tx_sem_ = xSemaphoreCreateBinary();
    if (!tx_sem_) return ESP_ERR_NO_MEM;

    const size_t frame_bytes = static_cast<size_t>(cfg_.width) * cfg_.height * 2U;
    frame_ = static_cast<uint8_t*>(
        heap_caps_malloc(frame_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!frame_) {
        ESP_LOGE(TAG, "Unable to allocate %u-byte PSRAM framebuffer",
                 static_cast<unsigned>(frame_bytes));
        return ESP_ERR_NO_MEM;
    }

    stripe_bytes_ = static_cast<size_t>(cfg_.width) * kStripeRows * 2U;
    stripe_ = static_cast<uint8_t*>(heap_caps_aligned_alloc(
        4, stripe_bytes_, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (!stripe_) return ESP_ERR_NO_MEM;

    spi_bus_config_t bus = {};
    bus.sclk_io_num = cfg_.pin_sck;
    bus.mosi_io_num = cfg_.pin_mosi;
    bus.miso_io_num = -1;
    bus.quadwp_io_num = -1;
    bus.quadhd_io_num = -1;
    bus.max_transfer_sz = static_cast<int>(stripe_bytes_);
    esp_err_t ret = spi_bus_initialize(cfg_.spi_host, &bus, SPI_DMA_CH_AUTO);
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) return ret;

    esp_lcd_panel_io_spi_config_t io_cfg = {};
    io_cfg.dc_gpio_num = cfg_.pin_dc;
    io_cfg.cs_gpio_num = cfg_.pin_cs;
    io_cfg.pclk_hz = cfg_.pclk_hz;
    io_cfg.lcd_cmd_bits = 8;
    io_cfg.lcd_param_bits = 8;
    io_cfg.spi_mode = 0;
    io_cfg.trans_queue_depth = 4;
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_io_spi(
                            static_cast<esp_lcd_spi_bus_handle_t>(cfg_.spi_host),
                            &io_cfg, &io_),
                        TAG, "new panel IO");

    esp_lcd_panel_io_callbacks_t callbacks = {};
    callbacks.on_color_trans_done = ColorTransferDone;
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_register_event_callbacks(
                            io_, &callbacks, this),
                        TAG, "register callback");

    esp_lcd_panel_dev_config_t panel_cfg = {};
    panel_cfg.reset_gpio_num = cfg_.pin_rst;
    panel_cfg.rgb_ele_order = cfg_.bgr ? LCD_RGB_ELEMENT_ORDER_BGR
                                       : LCD_RGB_ELEMENT_ORDER_RGB;
    panel_cfg.bits_per_pixel = 16;
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_st7789(io_, &panel_cfg, &panel_),
                        TAG, "new ST7789 panel");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_reset(panel_), TAG, "panel reset");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_init(panel_), TAG, "panel init");
    (void)esp_lcd_panel_invert_color(panel_, cfg_.invert_color);
    (void)esp_lcd_panel_swap_xy(panel_, cfg_.swap_xy);
    (void)esp_lcd_panel_mirror(panel_, cfg_.mirror_x, cfg_.mirror_y);
    (void)esp_lcd_panel_set_gap(panel_, cfg_.gap_x, cfg_.gap_y);
    (void)esp_lcd_panel_disp_on_off(panel_, true);

    Clear(status_color::kBlack);
    ESP_RETURN_ON_ERROR(Flush(), TAG, "initial clear");
    ESP_LOGI(TAG, "ST7789 ready: %ux%u, SCK=%d MOSI=%d CS=%d DC=%d",
             cfg_.width, cfg_.height, cfg_.pin_sck, cfg_.pin_mosi,
             cfg_.pin_cs, cfg_.pin_dc);
    return ESP_OK;
}

void StatusLcd::SetPixel(int x, int y, uint16_t color) {
    if (!frame_ || x < 0 || y < 0 || x >= cfg_.width || y >= cfg_.height) return;
    const size_t offset = (static_cast<size_t>(y) * cfg_.width + x) * 2U;
    frame_[offset] = static_cast<uint8_t>(color >> 8);
    frame_[offset + 1] = static_cast<uint8_t>(color & 0xFFU);
}

void StatusLcd::Clear(uint16_t color) {
    FillRect(0, 0, cfg_.width, cfg_.height, color);
}

void StatusLcd::FillRect(int x, int y, int width, int height, uint16_t color) {
    if (!frame_ || width <= 0 || height <= 0) return;
    const int x0 = std::max(0, x);
    const int y0 = std::max(0, y);
    const int x1 = std::min<int>(cfg_.width, x + width);
    const int y1 = std::min<int>(cfg_.height, y + height);
    for (int row = y0; row < y1; ++row) {
        for (int col = x0; col < x1; ++col) SetPixel(col, row, color);
    }
}

const uint8_t* StatusLcd::Glyph(char c) {
    const unsigned char uc = static_cast<unsigned char>(c);
    c = static_cast<char>(std::toupper(uc));
    if (c >= '0' && c <= '9') return kDigits[c - '0'];
    if (c >= 'A' && c <= 'Z') return kLetters[c - 'A'];
    switch (c) {
        case ' ': return kSpace;
        case '-': return kDash;
        case '.': return kDot;
        case ':': return kColon;
        case '%': return kPercent;
        case '!': return kBang;
        default: return kUnknown;
    }
}

void StatusLcd::DrawText(int x, int y, const char* text, int scale,
                         uint16_t color) {
    if (!frame_ || !text || scale <= 0) return;
    int cursor_x = x;
    for (const char* p = text; *p; ++p) {
        const uint8_t* glyph = Glyph(*p);
        for (int col = 0; col < 5; ++col) {
            for (int row = 0; row < 7; ++row) {
                if ((glyph[col] & (1U << row)) != 0) {
                    FillRect(cursor_x + col * scale, y + row * scale,
                             scale, scale, color);
                }
            }
        }
        cursor_x += 6 * scale;
        if (cursor_x >= cfg_.width) break;
    }
}

void StatusLcd::DrawMonoGlyph16(int x, int y, const uint8_t* glyph,
                                int size_px, uint16_t color) {
    if (!frame_ || !glyph || size_px <= 0) return;
    for (int row = 0; row < 16; ++row) {
        const uint16_t bits =
            (static_cast<uint16_t>(glyph[row * 2]) << 8) |
            static_cast<uint16_t>(glyph[row * 2 + 1]);
        const int top = y + row * size_px / 16;
        const int bottom = y + (row + 1) * size_px / 16;
        for (int col = 0; col < 16; ++col) {
            if ((bits & (1U << (15 - col))) != 0) {
                const int left = x + col * size_px / 16;
                const int right = x + (col + 1) * size_px / 16;
                FillRect(left, top, right - left, bottom - top, color);
            }
        }
    }
}

esp_err_t StatusLcd::Flush() {
    if (!Ready()) return ESP_ERR_INVALID_STATE;
    const size_t row_bytes = static_cast<size_t>(cfg_.width) * 2U;
    for (uint16_t row = 0; row < cfg_.height;
         row = static_cast<uint16_t>(row + kStripeRows)) {
        const uint16_t rows = std::min<uint16_t>(
            kStripeRows, static_cast<uint16_t>(cfg_.height - row));
        memcpy(stripe_, frame_ + static_cast<size_t>(row) * row_bytes,
               static_cast<size_t>(rows) * row_bytes);
        const uint32_t expected = done_count_.load(std::memory_order_acquire) + 1;
        ESP_RETURN_ON_ERROR(esp_lcd_panel_draw_bitmap(
                                panel_, 0, row, cfg_.width,
                                static_cast<uint16_t>(row + rows), stripe_),
                            TAG, "draw stripe");
        if (!WaitDone(expected, 1000)) return ESP_ERR_TIMEOUT;
    }
    return ESP_OK;
}

esp_err_t StatusLcd::FlushRows(uint16_t y, uint16_t height) {
    if (!Ready() || height == 0 || y >= cfg_.height) {
        return ESP_ERR_INVALID_ARG;
    }
    const uint16_t end = std::min<uint16_t>(
        cfg_.height, static_cast<uint16_t>(y + height));
    const size_t row_bytes = static_cast<size_t>(cfg_.width) * 2U;
    for (uint16_t row = y; row < end;
         row = static_cast<uint16_t>(row + kStripeRows)) {
        const uint16_t rows = std::min<uint16_t>(
            kStripeRows, static_cast<uint16_t>(end - row));
        memcpy(stripe_, frame_ + static_cast<size_t>(row) * row_bytes,
               static_cast<size_t>(rows) * row_bytes);
        const uint32_t expected =
            done_count_.load(std::memory_order_acquire) + 1;
        ESP_RETURN_ON_ERROR(
            esp_lcd_panel_draw_bitmap(panel_, 0, row, cfg_.width,
                                      static_cast<uint16_t>(row + rows),
                                      stripe_),
            TAG, "draw rows");
        if (!WaitDone(expected, 1000)) return ESP_ERR_TIMEOUT;
    }
    return ESP_OK;
}

esp_err_t StatusLcd::DrawRgb565Bitmap(uint16_t x, uint16_t y,
                                      uint16_t width, uint16_t height,
                                      const void* pixels) {
    if (!Ready() || !pixels || width == 0 || height == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (x + width > cfg_.width || y + height > cfg_.height) {
        return ESP_ERR_INVALID_SIZE;
    }

    const auto* src = static_cast<const uint8_t*>(pixels);
    const size_t row_bytes = static_cast<size_t>(width) * 2U;
    const uint16_t max_rows = static_cast<uint16_t>(stripe_bytes_ / row_bytes);
    if (max_rows == 0) return ESP_ERR_INVALID_SIZE;

    for (uint16_t row = 0; row < height;
         row = static_cast<uint16_t>(row + max_rows)) {
        const uint16_t rows = std::min<uint16_t>(
            max_rows, static_cast<uint16_t>(height - row));
        memcpy(stripe_, src + static_cast<size_t>(row) * row_bytes,
               static_cast<size_t>(rows) * row_bytes);
        const uint32_t expected = done_count_.load(std::memory_order_acquire) + 1;
        ESP_RETURN_ON_ERROR(
            esp_lcd_panel_draw_bitmap(panel_, x, static_cast<uint16_t>(y + row),
                                      static_cast<uint16_t>(x + width),
                                      static_cast<uint16_t>(y + row + rows), stripe_),
            TAG, "draw camera stripe");
        if (!WaitDone(expected, 1000)) return ESP_ERR_TIMEOUT;
    }
    return ESP_OK;
}
