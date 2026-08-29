#pragma once

// SPL07-003 pressure/temperature sensor driver. It attaches to the board's
// existing I2C bus, checks the SPL07 product ID, loads all 21 calibration
// bytes, and reports compensated pressure in Pa.

#include "driver/i2c_master.h"
#include "esp_err.h"

#include <cstddef>
#include <cstdint>

class Spl07 {
public:
    // Probe the default 0x77 address first and then the alternate 0x76 address.
    esp_err_t Init(i2c_master_bus_handle_t bus);
    // Read one compensated sample. Either output pointer may be null.
    esp_err_t Read(float* pressure_pa, float* temp_c);
    bool Ready() const { return dev_ != nullptr; }
    uint8_t Address() const { return address_; }

private:
    esp_err_t TryAddress(i2c_master_bus_handle_t bus, uint8_t address);
    esp_err_t ReadRegs(uint8_t reg, uint8_t* buffer, size_t size);
    esp_err_t WriteReg(uint8_t reg, uint8_t value);
    esp_err_t ReadCoefficients();
    void Detach();

    i2c_master_dev_handle_t dev_ = nullptr;
    uint8_t address_ = 0;

    // Signed calibration coefficients stored by the SPL07-003.
    int32_t c0_ = 0;
    int32_t c1_ = 0;
    int32_t c00_ = 0;
    int32_t c10_ = 0;
    int32_t c01_ = 0;
    int32_t c11_ = 0;
    int32_t c20_ = 0;
    int32_t c21_ = 0;
    int32_t c30_ = 0;
    int32_t c31_ = 0;
    int32_t c40_ = 0;

    float pressure_scale_ = 1.0f;
    float temperature_scale_ = 1.0f;
};
