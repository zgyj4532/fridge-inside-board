#pragma once

#include <cstdint>

#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_lcd_types.h"

struct StatusOledConfig {
    int pin_sda;
    int pin_scl;
    uint16_t width = 128;
    uint16_t height = 64;
    uint32_t clock_hz = 400 * 1000;
    bool rotate_180 = false;
};

// Minimal framebuffer-backed SSD1306 status display. Init() probes the two
// common I2C addresses (0x3C and 0x3D), so an absent OLED does not stop boot.
class StatusOled {
public:
    StatusOled() = default;
    ~StatusOled();

    StatusOled(const StatusOled&) = delete;
    StatusOled& operator=(const StatusOled&) = delete;

    esp_err_t Init(const StatusOledConfig& cfg);
    esp_err_t Flush();
    bool Ready() const { return ready_; }
    uint8_t Address() const { return address_; }

    void Clear(bool on = false);
    void DrawText(int x, int y, const char* text, int scale = 1,
                  bool on = true);

private:
    static const uint8_t* Glyph(char c);
    void SetPixel(int x, int y, bool on);
    void Cleanup();

    StatusOledConfig cfg_ = {};
    i2c_master_bus_handle_t bus_ = nullptr;
    esp_lcd_panel_io_handle_t io_ = nullptr;
    esp_lcd_panel_handle_t panel_ = nullptr;
    uint8_t* frame_ = nullptr;
    uint8_t address_ = 0;
    bool ready_ = false;
};
