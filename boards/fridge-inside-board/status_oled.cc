#include "status_oled.h"

#include <cctype>
#include <cstring>
#include <initializer_list>

#include "esp_heap_caps.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_log.h"

namespace {
constexpr const char* TAG = "status_oled";

constexpr uint8_t kDigits[10][5] = {
    {0x3E, 0x51, 0x49, 0x45, 0x3E}, {0x00, 0x42, 0x7F, 0x40, 0x00},
    {0x42, 0x61, 0x51, 0x49, 0x46}, {0x21, 0x41, 0x45, 0x4B, 0x31},
    {0x18, 0x14, 0x12, 0x7F, 0x10}, {0x27, 0x45, 0x45, 0x45, 0x39},
    {0x3C, 0x4A, 0x49, 0x49, 0x30}, {0x01, 0x71, 0x09, 0x05, 0x03},
    {0x36, 0x49, 0x49, 0x49, 0x36}, {0x06, 0x49, 0x49, 0x29, 0x1E},
};

constexpr uint8_t kLetters[26][5] = {
    {0x7E, 0x11, 0x11, 0x11, 0x7E}, {0x7F, 0x49, 0x49, 0x49, 0x36},
    {0x3E, 0x41, 0x41, 0x41, 0x22}, {0x7F, 0x41, 0x41, 0x22, 0x1C},
    {0x7F, 0x49, 0x49, 0x49, 0x41}, {0x7F, 0x09, 0x09, 0x09, 0x01},
    {0x3E, 0x41, 0x49, 0x49, 0x7A}, {0x7F, 0x08, 0x08, 0x08, 0x7F},
    {0x00, 0x41, 0x7F, 0x41, 0x00}, {0x20, 0x40, 0x41, 0x3F, 0x01},
    {0x7F, 0x08, 0x14, 0x22, 0x41}, {0x7F, 0x40, 0x40, 0x40, 0x40},
    {0x7F, 0x02, 0x0C, 0x02, 0x7F}, {0x7F, 0x04, 0x08, 0x10, 0x7F},
    {0x3E, 0x41, 0x41, 0x41, 0x3E}, {0x7F, 0x09, 0x09, 0x09, 0x06},
    {0x3E, 0x41, 0x51, 0x21, 0x5E}, {0x7F, 0x09, 0x19, 0x29, 0x46},
    {0x46, 0x49, 0x49, 0x49, 0x31}, {0x01, 0x01, 0x7F, 0x01, 0x01},
    {0x3F, 0x40, 0x40, 0x40, 0x3F}, {0x1F, 0x20, 0x40, 0x20, 0x1F},
    {0x3F, 0x40, 0x38, 0x40, 0x3F}, {0x63, 0x14, 0x08, 0x14, 0x63},
    {0x07, 0x08, 0x70, 0x08, 0x07}, {0x61, 0x51, 0x49, 0x45, 0x43},
};

constexpr uint8_t kSpace[5] = {};
constexpr uint8_t kDash[5] = {0x08, 0x08, 0x08, 0x08, 0x08};
constexpr uint8_t kDot[5] = {0x00, 0x60, 0x60, 0x00, 0x00};
constexpr uint8_t kColon[5] = {0x00, 0x36, 0x36, 0x00, 0x00};
constexpr uint8_t kPercent[5] = {0x62, 0x64, 0x08, 0x13, 0x23};
constexpr uint8_t kUnknown[5] = {0x02, 0x01, 0x51, 0x09, 0x06};
}  // namespace

StatusOled::~StatusOled() {
    Cleanup();
}

void StatusOled::Cleanup() {
    ready_ = false;
    address_ = 0;
    if (panel_) {
        esp_lcd_panel_del(panel_);
        panel_ = nullptr;
    }
    if (io_) {
        esp_lcd_panel_io_del(io_);
        io_ = nullptr;
    }
    if (bus_) {
        i2c_del_master_bus(bus_);
        bus_ = nullptr;
    }
    if (frame_) {
        heap_caps_free(frame_);
        frame_ = nullptr;
    }
}

esp_err_t StatusOled::Init(const StatusOledConfig& cfg) {
    cfg_ = cfg;
    const size_t frame_bytes =
        static_cast<size_t>(cfg_.width) * cfg_.height / 8U;
    frame_ = static_cast<uint8_t*>(heap_caps_calloc(
        1, frame_bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (!frame_) return ESP_ERR_NO_MEM;

    i2c_master_bus_config_t bus_cfg = {};
    bus_cfg.i2c_port = -1;
    bus_cfg.sda_io_num = static_cast<gpio_num_t>(cfg_.pin_sda);
    bus_cfg.scl_io_num = static_cast<gpio_num_t>(cfg_.pin_scl);
    bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_cfg.glitch_ignore_cnt = 7;
    bus_cfg.flags.enable_internal_pullup = true;
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &bus_);
    if (err != ESP_OK) {
        Cleanup();
        return err;
    }

    for (const uint8_t candidate : {uint8_t{0x3C}, uint8_t{0x3D}}) {
        if (i2c_master_probe(bus_, candidate, 100) == ESP_OK) {
            address_ = candidate;
            break;
        }
    }
    if (address_ == 0) {
        ESP_LOGW(TAG, "No OLED ACK at 0x3C/0x3D on SDA=%d SCL=%d",
                 cfg_.pin_sda, cfg_.pin_scl);
        Cleanup();
        return ESP_ERR_NOT_FOUND;
    }

    esp_lcd_panel_io_i2c_config_t io_cfg = {};
    io_cfg.dev_addr = address_;
    io_cfg.scl_speed_hz = cfg_.clock_hz;
    io_cfg.control_phase_bytes = 1;
    io_cfg.dc_bit_offset = 6;
    io_cfg.lcd_cmd_bits = 8;
    io_cfg.lcd_param_bits = 8;
    err = esp_lcd_new_panel_io_i2c(bus_, &io_cfg, &io_);
    if (err != ESP_OK) {
        Cleanup();
        return err;
    }

    esp_lcd_panel_ssd1306_config_t oled_cfg = {};
    oled_cfg.height = static_cast<uint8_t>(cfg_.height);
    esp_lcd_panel_dev_config_t panel_cfg = {};
    panel_cfg.reset_gpio_num = -1;
    panel_cfg.bits_per_pixel = 1;
    panel_cfg.vendor_config = &oled_cfg;
    err = esp_lcd_new_panel_ssd1306(io_, &panel_cfg, &panel_);
    if (err == ESP_OK) err = esp_lcd_panel_reset(panel_);
    if (err == ESP_OK) err = esp_lcd_panel_init(panel_);
    if (err == ESP_OK && cfg_.rotate_180) {
        err = esp_lcd_panel_mirror(panel_, true, true);
    }
    if (err == ESP_OK) err = esp_lcd_panel_disp_on_off(panel_, true);
    if (err != ESP_OK) {
        Cleanup();
        return err;
    }

    ready_ = true;
    Clear();
    err = Flush();
    if (err != ESP_OK) {
        Cleanup();
        return err;
    }
    ESP_LOGI(TAG,
             "SSD1306 ready: %ux%u address=0x%02X SDA=%d SCL=%d rotation=%d",
             cfg_.width, cfg_.height, address_, cfg_.pin_sda, cfg_.pin_scl,
             cfg_.rotate_180 ? 180 : 0);
    return ESP_OK;
}

void StatusOled::SetPixel(int x, int y, bool on) {
    if (!frame_ || x < 0 || y < 0 || x >= cfg_.width || y >= cfg_.height) return;
    const size_t offset = static_cast<size_t>(y / 8) * cfg_.width + x;
    const uint8_t mask = static_cast<uint8_t>(1U << (y & 7));
    if (on) {
        frame_[offset] |= mask;
    } else {
        frame_[offset] &= static_cast<uint8_t>(~mask);
    }
}

void StatusOled::Clear(bool on) {
    if (!frame_) return;
    memset(frame_, on ? 0xFF : 0x00,
           static_cast<size_t>(cfg_.width) * cfg_.height / 8U);
}

const uint8_t* StatusOled::Glyph(char c) {
    c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    if (c >= '0' && c <= '9') return kDigits[c - '0'];
    if (c >= 'A' && c <= 'Z') return kLetters[c - 'A'];
    switch (c) {
        case ' ': return kSpace;
        case '-': return kDash;
        case '.': return kDot;
        case ':': return kColon;
        case '%': return kPercent;
        default: return kUnknown;
    }
}

void StatusOled::DrawText(int x, int y, const char* text, int scale, bool on) {
    if (!frame_ || !text || scale <= 0) return;
    int cursor_x = x;
    for (const char* p = text; *p; ++p) {
        const uint8_t* glyph = Glyph(*p);
        for (int col = 0; col < 5; ++col) {
            for (int row = 0; row < 7; ++row) {
                if ((glyph[col] & (1U << row)) == 0) continue;
                for (int sx = 0; sx < scale; ++sx) {
                    for (int sy = 0; sy < scale; ++sy) {
                        SetPixel(cursor_x + col * scale + sx,
                                 y + row * scale + sy, on);
                    }
                }
            }
        }
        cursor_x += 6 * scale;
        if (cursor_x >= cfg_.width) break;
    }
}

esp_err_t StatusOled::Flush() {
    if (!Ready()) return ESP_ERR_INVALID_STATE;
    return esp_lcd_panel_draw_bitmap(panel_, 0, 0, cfg_.width, cfg_.height,
                                     frame_);
}
