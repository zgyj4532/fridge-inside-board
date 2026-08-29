#include "spl07.h"

#include "config.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace {
constexpr const char* TAG = "SPL07";
constexpr int kI2cTimeoutMs = 1000;

constexpr uint8_t kExpectedChipId = 0x11;
constexpr uint8_t kRegPressure = 0x00;
constexpr uint8_t kRegPressureConfig = 0x06;
constexpr uint8_t kRegTemperatureConfig = 0x07;
constexpr uint8_t kRegMeasurementConfig = 0x08;
constexpr uint8_t kRegGeneralConfig = 0x09;
constexpr uint8_t kRegReset = 0x0C;
constexpr uint8_t kRegId = 0x0D;
constexpr uint8_t kRegCoefficients = 0x10;

// Pressure: 8 measurements/s, 16x oversampling. Temperature: 8/s, 1x.
constexpr uint8_t kPressureConfig = (0x3U << 4) | 0x4U;
constexpr uint8_t kTemperatureConfig = (0x3U << 4) | 0x0U;
constexpr uint8_t kPressureShift = 1U << 2;
constexpr uint8_t kContinuousPressureAndTemperature = 0x07;
constexpr uint8_t kSensorAndCoefficientsReady = 0xC0;

constexpr float kScale16x = 253952.0f;
constexpr float kScale1x = 524288.0f;

int32_t SignExtend(uint32_t value, int bits) {
    const uint32_t sign = 1U << (bits - 1);
    return static_cast<int32_t>((value ^ sign) - sign);
}
}  // namespace

esp_err_t Spl07::ReadRegs(uint8_t reg, uint8_t* buffer, size_t size) {
    return i2c_master_transmit_receive(dev_, &reg, 1, buffer, size,
                                       kI2cTimeoutMs);
}

esp_err_t Spl07::WriteReg(uint8_t reg, uint8_t value) {
    const uint8_t data[2] = {reg, value};
    // SPL07 register writes can briefly leave the device busy. The datasheet
    // allows short write-cycle delays; retrying also makes a shared four-wire
    // module tolerant of a single transient NACK.
    esp_err_t err = ESP_FAIL;
    for (int attempt = 0; attempt < 3; ++attempt) {
        vTaskDelay(pdMS_TO_TICKS(1));
        err = i2c_master_transmit(dev_, data, sizeof data, kI2cTimeoutMs);
        if (err == ESP_OK) return ESP_OK;
    }
    return err;
}

void Spl07::Detach() {
    if (dev_) {
        (void)i2c_master_bus_rm_device(dev_);
        dev_ = nullptr;
    }
    address_ = 0;
}

esp_err_t Spl07::Init(i2c_master_bus_handle_t bus) {
    if (!bus) return ESP_ERR_INVALID_ARG;

    const uint8_t addresses[] = {SPL07_ADDR_DEFAULT, SPL07_ADDR_ALTERNATE};
    esp_err_t last_error = ESP_ERR_NOT_FOUND;
    for (uint8_t address : addresses) {
        last_error = TryAddress(bus, address);
        if (last_error == ESP_OK) return ESP_OK;
    }
    return last_error;
}

esp_err_t Spl07::TryAddress(i2c_master_bus_handle_t bus, uint8_t address) {
    Detach();

    i2c_device_config_t device_config = {};
    device_config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    device_config.device_address = address;
    device_config.scl_speed_hz = 400000;
    esp_err_t err = i2c_master_bus_add_device(bus, &device_config, &dev_);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "add_device at 0x%02x failed: %s", address,
                 esp_err_to_name(err));
        dev_ = nullptr;
        return err;
    }

    uint8_t chip_id = 0;
    err = ReadRegs(kRegId, &chip_id, 1);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "probe at 0x%02x failed: %s", address,
                 esp_err_to_name(err));
        Detach();
        return err;
    }
    ESP_LOGI(TAG, "chip id = 0x%02x at address 0x%02x", chip_id, address);
    if (chip_id != kExpectedChipId) {
        ESP_LOGW(TAG, "unexpected chip id at 0x%02x (expected 0x%02x)",
                 address, kExpectedChipId);
        Detach();
        return ESP_ERR_NOT_FOUND;
    }

    err = WriteReg(kRegReset, 0x09);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "reset at 0x%02x failed: %s", address,
                 esp_err_to_name(err));
        Detach();
        return err;
    }

    bool ready = false;
    for (int attempt = 0; attempt < 100; ++attempt) {
        uint8_t status = 0;
        err = ReadRegs(kRegMeasurementConfig, &status, 1);
        if (err == ESP_OK &&
            (status & kSensorAndCoefficientsReady) ==
                kSensorAndCoefficientsReady) {
            ready = true;
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    if (!ready) {
        ESP_LOGW(TAG, "sensor/coefficient readiness timed out at 0x%02x",
                 address);
        Detach();
        return err == ESP_OK ? ESP_ERR_TIMEOUT : err;
    }

    err = ReadCoefficients();
    if (err == ESP_OK) err = WriteReg(kRegPressureConfig, kPressureConfig);
    if (err == ESP_OK) {
        // SPL07 TMP_CFG bit 3 is reserved; rate=8 Hz occupies bits 7:4.
        err = WriteReg(kRegTemperatureConfig, kTemperatureConfig);
    }
    if (err == ESP_OK) err = WriteReg(kRegGeneralConfig, kPressureShift);
    if (err == ESP_OK) {
        // MEAS_CFG bit 3 selects the temperature source. Writing 0x07 keeps
        // TMP_EXT clear (internal ASIC sensor) and enables continuous P+T.
        err = WriteReg(kRegMeasurementConfig,
                       kContinuousPressureAndTemperature);
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "configuration at 0x%02x failed: %s", address,
                 esp_err_to_name(err));
        Detach();
        return err;
    }

    pressure_scale_ = kScale16x;
    temperature_scale_ = kScale1x;
    address_ = address;
    ESP_LOGI(TAG, "ready at 0x%02x (continuous pressure + temperature)",
             address_);
    return ESP_OK;
}

esp_err_t Spl07::ReadCoefficients() {
    uint8_t coefficients[21] = {};
    const esp_err_t err = ReadRegs(kRegCoefficients, coefficients,
                                   sizeof coefficients);
    if (err != ESP_OK) return err;

    c0_ = SignExtend((coefficients[0] << 4) | (coefficients[1] >> 4), 12);
    c1_ = SignExtend(((coefficients[1] & 0x0F) << 8) | coefficients[2], 12);
    c00_ = SignExtend((coefficients[3] << 12) | (coefficients[4] << 4) |
                          (coefficients[5] >> 4),
                      20);
    c10_ = SignExtend(((coefficients[5] & 0x0F) << 16) |
                          (coefficients[6] << 8) | coefficients[7],
                      20);
    c01_ = SignExtend((coefficients[8] << 8) | coefficients[9], 16);
    c11_ = SignExtend((coefficients[10] << 8) | coefficients[11], 16);
    c20_ = SignExtend((coefficients[12] << 8) | coefficients[13], 16);
    c21_ = SignExtend((coefficients[14] << 8) | coefficients[15], 16);
    c30_ = SignExtend((coefficients[16] << 8) | coefficients[17], 16);
    c31_ = SignExtend((coefficients[18] << 4) | (coefficients[19] >> 4), 12);
    c40_ = SignExtend(((coefficients[19] & 0x0F) << 8) | coefficients[20], 12);
    return ESP_OK;
}

esp_err_t Spl07::Read(float* pressure_pa, float* temp_c) {
    if (!dev_) return ESP_ERR_INVALID_STATE;

    uint8_t data[6] = {};
    const esp_err_t err = ReadRegs(kRegPressure, data, sizeof data);
    if (err != ESP_OK) return err;

    const int32_t raw_pressure =
        SignExtend((data[0] << 16) | (data[1] << 8) | data[2], 24);
    const int32_t raw_temperature =
        SignExtend((data[3] << 16) | (data[4] << 8) | data[5], 24);
    const float pressure_scaled =
        static_cast<float>(raw_pressure) / pressure_scale_;
    const float temperature_scaled =
        static_cast<float>(raw_temperature) / temperature_scale_;

    if (temp_c) {
        *temp_c = static_cast<float>(c0_) * 0.5f +
                  static_cast<float>(c1_) * temperature_scaled;
    }
    if (pressure_pa) {
        *pressure_pa =
            static_cast<float>(c00_) +
            pressure_scaled *
                (static_cast<float>(c10_) +
                 pressure_scaled *
                     (static_cast<float>(c20_) +
                      pressure_scaled *
                          (static_cast<float>(c30_) +
                           pressure_scaled * static_cast<float>(c40_)))) +
            temperature_scaled * static_cast<float>(c01_) +
            temperature_scaled * pressure_scaled *
                (static_cast<float>(c11_) +
                 pressure_scaled *
                     (static_cast<float>(c21_) +
                      pressure_scaled * static_cast<float>(c31_)));
    }
    return ESP_OK;
}
