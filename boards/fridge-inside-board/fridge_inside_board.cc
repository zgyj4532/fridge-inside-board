// ESP32-S3 refrigerator interior board with camera, audio, environment sensors,
// light-triggered door snapshots, PIR, gas sensing, and ToF.
#include "board.h"
#include "config.h"
#include "sht30.h"
#include "spl07.h"
#include "status_lcd.h"

#include "agent_link.h"
#include "board1_agent_client.h"
#include "board1_network.h"
#include "esp_camera.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_heap_caps.h"
#include "driver/i2c_master.h"
#include "driver/i2s_std.h"
#include "img_converters.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/queue.h"
#include "freertos/stream_buffer.h"
#include "freertos/task.h"
#include "vl53l0x.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace {
constexpr const char* TAG = "FridgeInside";

enum CaptureRequest : uint32_t {
    kCaptureApp = 1U << 0,
    kCaptureButton = 1U << 1,
    kCapturePeriodic = 1U << 2,
    kCaptureDoorClosed = 1U << 3,
};

enum class DoorLightState : uint8_t {
    kUnknown,
    kOpen,
    kClosed,
};

constexpr DoorLightState ClassifyDoorLight(uint16_t raw,
                                            DoorLightState current) {
    if (raw <= LIGHT_DOOR_CLOSED_MAX_RAW) return DoorLightState::kClosed;
    if (raw >= LIGHT_DOOR_OPEN_MIN_RAW) return DoorLightState::kOpen;
    return current;
}

static_assert(ClassifyDoorLight(2000, DoorLightState::kUnknown) ==
              DoorLightState::kClosed,
              "dark/low light must mean CLOSED");
static_assert(ClassifyDoorLight(3000, DoorLightState::kUnknown) ==
              DoorLightState::kOpen,
              "bright/high light must mean OPEN");
static_assert(ClassifyDoorLight(2500, DoorLightState::kClosed) ==
              DoorLightState::kClosed,
              "hysteresis must retain CLOSED");
static_assert(ClassifyDoorLight(2500, DoorLightState::kOpen) ==
              DoorLightState::kOpen,
              "hysteresis must retain OPEN");

const char* DoorStateText(DoorLightState state) {
    switch (state) {
        case DoorLightState::kOpen: return "OPEN";
        case DoorLightState::kClosed: return "CLOSED";
        default: return "WAIT";
    }
}

// Fixed 16x16 startup glyphs use the same row-major, MSB-first format as the
// outside-board CJK renderer. The six bitmaps were generated from GNU Unifont
// (GPL-2.0-or-later with the font embedding exception); keeping only the title
// avoids adding the outside-board's 681 KiB full CJK asset to this firmware.
constexpr uint8_t kStartupTitleGlyphs[6][32] = {
    // 食 U+98DF
    {0x03, 0x00, 0x04, 0x80, 0x0E, 0x40, 0x13, 0x20,
     0xDF, 0xF8, 0x10, 0x20, 0x1F, 0xE0, 0x10, 0x20,
     0x1F, 0xE0, 0x10, 0x10, 0x11, 0xA0, 0x10, 0x60,
     0x16, 0x30, 0x18, 0x18, 0x10, 0x00, 0x00, 0x00},
    // 鲜 U+9C9C
    {0x08, 0x44, 0x0F, 0x28, 0x11, 0x7E, 0x12, 0x10,
     0x3F, 0x10, 0x55, 0x10, 0x15, 0x7C, 0x1F, 0x10,
     0x15, 0x10, 0x1F, 0x7C, 0x00, 0x10, 0x07, 0x10,
     0x38, 0x10, 0x10, 0x10, 0x00, 0x00, 0x00, 0x00},
    // 生 U+751F
    {0x02, 0x00, 0x22, 0x00, 0x22, 0x00, 0x3F, 0xF0,
     0x62, 0x00, 0xC2, 0x00, 0x82, 0x00, 0x02, 0x00,
     0x3F, 0xE0, 0x02, 0x00, 0x02, 0x00, 0x02, 0x00,
     0xFF, 0xF8, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00},
    // 冰 U+51B0
    {0x00, 0x40, 0x20, 0x40, 0x10, 0x40, 0x00, 0x68,
     0x07, 0x70, 0x11, 0x60, 0x11, 0x70, 0x11, 0x50,
     0x72, 0x48, 0x12, 0x48, 0x14, 0x44, 0x28, 0x40,
     0x00, 0x40, 0x00, 0xC0, 0x00, 0x00, 0x00, 0x00},
    // 箱 U+7BB1
    {0x10, 0x80, 0x3E, 0xF8, 0x39, 0x40, 0x4A, 0x20,
     0x88, 0x00, 0x11, 0xF0, 0x7D, 0x10, 0x11, 0x10,
     0x11, 0xF0, 0x35, 0x10, 0x35, 0xF0, 0x51, 0x10,
     0xD1, 0x10, 0x11, 0xF0, 0x00, 0x00, 0x00, 0x00},
    // 贴 U+8D34
    {0x00, 0x00, 0x00, 0x20, 0x3E, 0x20, 0x2A, 0x20,
     0x2A, 0x3E, 0x2A, 0x20, 0x2A, 0x20, 0x2A, 0x20,
     0x2A, 0xFC, 0x2A, 0x84, 0x2A, 0x84, 0x0C, 0x84,
     0x14, 0x84, 0x22, 0xFC, 0x20, 0x84, 0x00, 0x00},
};
}  // namespace

class FridgeInsideBoard : public Board {
public:
    FridgeInsideBoard() {
        InitPirPin();
        InitAdcSensors();
        InitDisplay();
        InitAudio();
        ShowHello();
        InitSensorI2c();
        InitEnvironmentSensors();
        InitDistanceSensor();
        RegisterIo();  // Board is constructed before agent_link_start().
        InitCameraFeature();
        if (spl07_ready_ || sht_ready_) {
            xTaskCreate(&SensorTaskEntry, "environment", 4096, this, 4, &task_);
        }
        if (xTaskCreateWithCaps(
                &SensorReporterTaskEntry, "sensor_report", 8192, this, 4,
                &sensor_reporter_task_,
                MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
            ESP_LOGE(TAG, "Sensor/light reporter PSRAM task allocation failed");
        }
        xTaskCreate(&AnalogTaskEntry, "analog_sensors", 4096, this, 4, &analog_task_);
        xTaskCreate(&PirTaskEntry, "pir", 3072, this, 4, &pir_task_);
        if (distance_ready_) {
            xTaskCreate(&DistanceTaskEntry, "vl53l0x", 4096, this, 4,
                        &distance_task_);
        }
        if (lcd_.Ready()) {
            xTaskCreate(&DisplayTaskEntry, "status_lcd", 4096, this, 3, &display_task_);
        }
    }

    const char* Name() const override { return "fridge-inside-board"; }
    uint32_t Capabilities() const override {
        uint32_t caps = AGENT_CAP_SENSOR;
        if (asr_ready_) {
            caps |= AGENT_CAP_MIC | AGENT_CAP_BUTTON | AGENT_CAP_RECORDING;
        }
        if (speaker_ready_) caps |= AGENT_CAP_SPEAKER;
        if (lcd_.Ready()) caps |= AGENT_CAP_SCREEN;
        if (camera_ready_) caps |= AGENT_CAP_CAMERA;
        return caps;
    }

    // Agent downlink audio is PCM16, 16 kHz, mono. Queue it without blocking
    // the BLE host task; PlayLoop drains the queue into the independent amp.
    void PlayAudio(const uint8_t* pcm16, size_t bytes) override {
        if (!speaker_ready_ || !play_buffer_ || !pcm16 || bytes == 0) return;
        const size_t sent = xStreamBufferSend(play_buffer_, pcm16, bytes, 0);
        if (sent < bytes) {
            ESP_LOGW(TAG, "Speaker queue full; dropped %u/%u bytes",
                     static_cast<unsigned>(bytes - sent),
                     static_cast<unsigned>(bytes));
        }
    }

    void AudioEnd() override {
        ESP_LOGD(TAG, "Agent audio segment ended; queued PCM will play out");
    }

private:
    struct VisionJob {
        uint8_t* jpeg = nullptr;
        size_t jpeg_bytes = 0;
        bool door_capture = false;
    };

    static constexpr UBaseType_t kVisionQueueDepth = 2;

    void InitPirPin() {
        gpio_config_t cfg = {};
        cfg.pin_bit_mask = 1ULL << PIR_SENSOR_PIN;
        cfg.mode = GPIO_MODE_INPUT;
        cfg.pull_up_en = GPIO_PULLUP_DISABLE;
        cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
        cfg.intr_type = GPIO_INTR_DISABLE;
        ESP_ERROR_CHECK(gpio_config(&cfg));
        ESP_LOGI(TAG, "PIR OUT ready on GPIO%d (active HIGH)",
                 static_cast<int>(PIR_SENSOR_PIN));
    }

    void InitSensorI2c() {
        i2c_master_bus_config_t bus_cfg = {};
        bus_cfg.i2c_port = SENSOR_I2C_PORT;
        bus_cfg.sda_io_num = SENSOR_I2C_SDA;
        bus_cfg.scl_io_num = SENSOR_I2C_SCL;
        bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
        bus_cfg.glitch_ignore_cnt = 7;
        bus_cfg.flags.enable_internal_pullup = 1;

        const esp_err_t err = i2c_new_master_bus(&bus_cfg, &sensor_i2c_bus_);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Shared sensor/camera I2C%d init failed: %s",
                     static_cast<int>(SENSOR_I2C_PORT), esp_err_to_name(err));
            sensor_i2c_bus_ = nullptr;
            return;
        }
        ESP_LOGI(TAG,
                 "Shared I2C%d ready: SDA=GPIO%d SCL=GPIO%d (VL53L0X 0x29, GC2145 0x3C, SHT30 0x44, SPL07 0x77/0x76)",
                 static_cast<int>(SENSOR_I2C_PORT),
                 static_cast<int>(SENSOR_I2C_SDA),
                 static_cast<int>(SENSOR_I2C_SCL));
    }

    void InitEnvironmentSensors() {
        if (!sensor_i2c_bus_) {
            ESP_LOGW(TAG, "Environment sensors unavailable because shared I2C is not ready");
            return;
        }
        spl07_ready_ = spl07_.Init(sensor_i2c_bus_) == ESP_OK;
        sht_ready_ = sht_.Init(sensor_i2c_bus_, SHT30_ADDR) == ESP_OK;
        if (!spl07_ready_) {
            ESP_LOGW(TAG,
                     "SPL07 unavailable after probing 0x%02x and 0x%02x; pressure reports disabled",
                     SPL07_ADDR_DEFAULT, SPL07_ADDR_ALTERNATE);
        }
        if (!sht_ready_) {
            ESP_LOGW(TAG, "SHT30 unavailable at 0x%02x; temperature/humidity reports disabled",
                     SHT30_ADDR);
        }
    }

    void InitDistanceSensor() {
        if (!sensor_i2c_bus_) {
            ESP_LOGW(TAG, "VL53L0X unavailable because shared I2C is not ready");
            return;
        }

        esp_err_t err = vl53l0x_create(&distance_sensor_, sensor_i2c_bus_);
        if (err == ESP_OK) err = vl53l0x_init(distance_sensor_);
        if (err == ESP_OK) {
            err = vl53l0x_set_profile(distance_sensor_, VL53L0X_PROFILE_LONG_RANGE);
        }
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "VL53L0X init failed at address 0x29: %s",
                     esp_err_to_name(err));
            return;
        }

        distance_ready_ = true;
        ESP_LOGI(TAG, "VL53L0X ready at 0x29 on shared I2C%d (long-range profile)",
                 static_cast<int>(SENSOR_I2C_PORT));
    }

    void InitDisplay() {
        const StatusLcdConfig cfg = {
            .spi_host = DISPLAY_SPI_HOST,
            .pin_sck = DISPLAY_PIN_SCK,
            .pin_mosi = DISPLAY_PIN_MOSI,
            .pin_cs = DISPLAY_PIN_CS,
            .pin_dc = DISPLAY_PIN_DC,
            .pin_rst = DISPLAY_PIN_RST,
            .width = DISPLAY_WIDTH,
            .height = DISPLAY_HEIGHT,
            .pclk_hz = DISPLAY_SPI_CLK_HZ,
            .invert_color = true,
            .bgr = false,
            .mirror_x = false,
            .mirror_y = false,
            .swap_xy = false,
            .gap_x = 0,
            .gap_y = 0,
        };
        const esp_err_t err = lcd_.Init(cfg);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "LCD disabled because ST7789 init failed: %s",
                     esp_err_to_name(err));
        }
    }

    struct MicStats {
        esp_err_t result = ESP_OK;
        uint32_t samples = 0;
        double rms = 0.0;
        int32_t peak = 0;
    };

    static MicStats CaptureMicStats(i2s_chan_handle_t rx,
                                    uint32_t sample_rate) {
        MicStats stats = {};
        int16_t pcm[512];
        int64_t sum = 0;
        uint64_t sum_squares = 0;
        while (stats.samples < sample_rate && stats.result == ESP_OK) {
            size_t bytes_read = 0;
            stats.result = i2s_channel_read(rx, pcm, sizeof(pcm),
                                            &bytes_read, 1000);
            const size_t count = bytes_read / sizeof(pcm[0]);
            for (size_t i = 0; i < count; ++i) {
                const int32_t value = pcm[i];
                const int32_t magnitude = value < 0 ? -value : value;
                if (magnitude > stats.peak) stats.peak = magnitude;
                sum += value;
                sum_squares += static_cast<uint64_t>(value * value);
            }
            stats.samples += static_cast<uint32_t>(count);
        }
        if (stats.result == ESP_OK && stats.samples > 0) {
            const double mean = static_cast<double>(sum) / stats.samples;
            double variance =
                static_cast<double>(sum_squares) / stats.samples - mean * mean;
            if (variance < 0.0) variance = 0.0;
            stats.rms = std::sqrt(variance);
        }
        return stats;
    }

    esp_err_t InitMicrophone() {
        i2s_chan_config_t chan_cfg =
            I2S_CHANNEL_DEFAULT_CONFIG(AUDIO_MIC_I2S_PORT, I2S_ROLE_MASTER);
        chan_cfg.dma_desc_num = 8;
        chan_cfg.dma_frame_num = 512;
        esp_err_t err = i2s_new_channel(&chan_cfg, nullptr, &mic_rx_);

        i2s_std_config_t std_cfg = {
            .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(AUDIO_SAMPLE_RATE),
            .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
                I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO),
            .gpio_cfg = {
                .mclk = I2S_GPIO_UNUSED,
                .bclk = AUDIO_MIC_PIN_BCLK,
                .ws = AUDIO_MIC_PIN_WS,
                .dout = I2S_GPIO_UNUSED,
                .din = AUDIO_MIC_PIN_DATA,
                .invert_flags = {},
            },
        };
        std_cfg.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT;
        if (err == ESP_OK) err = i2s_channel_init_std_mode(mic_rx_, &std_cfg);
        if (err == ESP_OK) err = i2s_channel_enable(mic_rx_);
        if (err != ESP_OK && mic_rx_) {
            (void)i2s_del_channel(mic_rx_);
            mic_rx_ = nullptr;
        }
        return err;
    }

    esp_err_t InitSpeaker() {
        i2s_chan_config_t chan_cfg =
            I2S_CHANNEL_DEFAULT_CONFIG(AUDIO_AMP_I2S_PORT, I2S_ROLE_MASTER);
        chan_cfg.auto_clear_after_cb = true;
        chan_cfg.dma_desc_num = 8;
        chan_cfg.dma_frame_num = 512;
        esp_err_t err = i2s_new_channel(&chan_cfg, &amp_tx_, nullptr);

        i2s_std_config_t std_cfg = {
            .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(AUDIO_SAMPLE_RATE),
            .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
                I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO),
            .gpio_cfg = {
                .mclk = I2S_GPIO_UNUSED,
                .bclk = AUDIO_AMP_PIN_BCLK,
                .ws = AUDIO_AMP_PIN_WS,
                .dout = AUDIO_AMP_PIN_DATA,
                .din = I2S_GPIO_UNUSED,
                .invert_flags = {},
            },
        };
        std_cfg.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT;
        if (err == ESP_OK) err = i2s_channel_init_std_mode(amp_tx_, &std_cfg);
        if (err == ESP_OK) err = i2s_channel_enable(amp_tx_);
        if (err != ESP_OK && amp_tx_) {
            (void)i2s_del_channel(amp_tx_);
            amp_tx_ = nullptr;
        }
        return err;
    }

    void InitAudio() {
        const esp_err_t mic_err = InitMicrophone();
        if (mic_err == ESP_OK) {
            mic_ready_ = true;
            ESP_LOGI(TAG,
                     "Microphone ready: PCM16 mono %d Hz BCLK=%d WS=%d DIN=%d",
                     AUDIO_SAMPLE_RATE, static_cast<int>(AUDIO_MIC_PIN_BCLK),
                     static_cast<int>(AUDIO_MIC_PIN_WS),
                     static_cast<int>(AUDIO_MIC_PIN_DATA));
            InitAsrButton();
        } else {
            ESP_LOGE(TAG, "Microphone I2S0 RX init failed: %s",
                     esp_err_to_name(mic_err));
        }

        const esp_err_t speaker_err = InitSpeaker();
        if (speaker_err != ESP_OK) {
            ESP_LOGE(TAG, "Speaker I2S1 TX init failed: %s",
                     esp_err_to_name(speaker_err));
            return;
        }
        play_buffer_ = xStreamBufferCreate(kPlayBufferBytes, 1);
        if (!play_buffer_ ||
            xTaskCreate(&PlayTaskEntry, "speaker_play", 8192, this, 5,
                        &play_task_) != pdPASS) {
            ESP_LOGE(TAG, "Speaker playback task/buffer allocation failed");
        } else {
            speaker_ready_ = true;
            ESP_LOGI(TAG,
                     "Speaker ready: PCM16 mono %d Hz BCLK=%d WS=%d DOUT=%d",
                     AUDIO_SAMPLE_RATE, static_cast<int>(AUDIO_AMP_PIN_BCLK),
                     static_cast<int>(AUDIO_AMP_PIN_WS),
                     static_cast<int>(AUDIO_AMP_PIN_DATA));
        }
    }

    void InitAsrButton() {
        gpio_config_t cfg = {};
        cfg.pin_bit_mask = 1ULL << AUDIO_ASR_BUTTON_PIN;
        cfg.mode = GPIO_MODE_INPUT;
        cfg.pull_up_en = GPIO_PULLUP_ENABLE;
        cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
        cfg.intr_type = GPIO_INTR_DISABLE;
        const esp_err_t err = gpio_config(&cfg);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "ASR BOOT button init failed: %s", esp_err_to_name(err));
            return;
        }
        if (xTaskCreate(&AsrTaskEntry, "mic_asr", 8192, this, 5, &asr_task_) !=
            pdPASS) {
            ESP_LOGE(TAG, "ASR task allocation failed");
            return;
        }
        asr_ready_ = true;
        ESP_LOGI(TAG,
                 "ASR ready: long-press BOOT/GPIO%d for 1s to start or stop live transcription",
                 static_cast<int>(AUDIO_ASR_BUTTON_PIN));
    }

    static void PlayTaskEntry(void* arg) {
        static_cast<FridgeInsideBoard*>(arg)->PlayLoop();
    }

    void PlayLoop() {
        int16_t pcm[256];
        while (true) {
            const size_t bytes = xStreamBufferReceive(
                play_buffer_, pcm, sizeof(pcm), portMAX_DELAY);
            if (bytes < sizeof(int16_t)) continue;
            size_t bytes_written = 0;
            const size_t aligned = bytes & ~size_t{1};
            const esp_err_t err = i2s_channel_write(
                amp_tx_, pcm, aligned, &bytes_written, 1000);
            if (err != ESP_OK || bytes_written != aligned) {
                ESP_LOGW(TAG, "Speaker write failed: %s bytes=%u/%u",
                         esp_err_to_name(err), static_cast<unsigned>(bytes_written),
                         static_cast<unsigned>(aligned));
            }
        }
    }

    esp_err_t QueueSpeakerPcmBlocking(const uint8_t* pcm16, size_t bytes) {
        if (!speaker_ready_ || !play_buffer_ || !pcm16 || bytes == 0) {
            return ESP_ERR_INVALID_STATE;
        }
        size_t offset = 0;
        while (offset < bytes) {
            const size_t sent = xStreamBufferSend(
                play_buffer_, pcm16 + offset, bytes - offset,
                pdMS_TO_TICKS(2000));
            if (sent == 0) return ESP_ERR_TIMEOUT;
            offset += sent;
        }
        return ESP_OK;
    }

    void WaitForSpeakerDrain(uint32_t timeout_ms) {
        const TickType_t started = xTaskGetTickCount();
        while (xStreamBufferBytesAvailable(play_buffer_) > 0 &&
               xTaskGetTickCount() - started < pdMS_TO_TICKS(timeout_ms)) {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        // Allow the final DMA block to leave the amplifier after the software
        // queue becomes empty.
        vTaskDelay(pdMS_TO_TICKS(30));
    }

    esp_err_t PlayCaptureBeep() {
        constexpr size_t kChunkSamples = 256;
        constexpr double kPi = 3.14159265358979323846;
        const size_t total_samples =
            static_cast<size_t>(AUDIO_SAMPLE_RATE) *
            CAPTURE_BEEP_DURATION_MS / 1000U;
        int16_t pcm[kChunkSamples] = {};
        for (size_t base = 0; base < total_samples; base += kChunkSamples) {
            const size_t count =
                std::min(kChunkSamples, total_samples - base);
            for (size_t i = 0; i < count; ++i) {
                const size_t sample = base + i;
                const double phase = 2.0 * kPi * CAPTURE_BEEP_FREQUENCY_HZ *
                                     sample / AUDIO_SAMPLE_RATE;
                pcm[i] = static_cast<int16_t>(
                    std::sin(phase) * CAPTURE_BEEP_AMPLITUDE);
            }
            const esp_err_t err = QueueSpeakerPcmBlocking(
                reinterpret_cast<const uint8_t*>(pcm),
                count * sizeof(pcm[0]));
            if (err != ESP_OK) return err;
        }
        WaitForSpeakerDrain(2000);
        return ESP_OK;
    }

    static esp_err_t QueueCaptureCompletePcm(const uint8_t* pcm16,
                                              size_t bytes,
                                              void* context) {
        auto* self = static_cast<FridgeInsideBoard*>(context);
        return self ? self->QueueSpeakerPcmBlocking(pcm16, bytes)
                    : ESP_ERR_INVALID_ARG;
    }

    void PlayCaptureCompleteAnnouncement() {
        if (!speaker_ready_) {
            ESP_LOGW(TAG, "B1_AUDIO capture-complete skipped: speaker unavailable");
            return;
        }
        Board1HttpResult result = {};
        const esp_err_t err = Board1AgentStreamCaptureComplete(
            &FridgeInsideBoard::QueueCaptureCompletePcm, this, &result);
        if (err == ESP_OK) {
            WaitForSpeakerDrain(10000);
            ESP_LOGI(TAG,
                     "B1_AUDIO played capture-complete prompt bytes=%u http=%d",
                     static_cast<unsigned>(result.response_bytes),
                     result.http_status);
        } else {
            ESP_LOGW(TAG,
                     "B1_AUDIO capture-complete prompt failed bytes=%u http=%d result=%s",
                     static_cast<unsigned>(result.response_bytes),
                     result.http_status, esp_err_to_name(err));
        }
    }

    static void AsrTaskEntry(void* arg) {
        static_cast<FridgeInsideBoard*>(arg)->AsrLoop();
    }

    static bool AsrButtonPressed() {
        return gpio_get_level(AUDIO_ASR_BUTTON_PIN) ==
               AUDIO_ASR_BUTTON_ACTIVE_LEVEL;
    }

    void MicrophoneHealthCheck() {
        const MicStats stats = CaptureMicStats(mic_rx_, AUDIO_SAMPLE_RATE);
        if (stats.result != ESP_OK || stats.samples == 0) {
            ESP_LOGW(TAG, "Microphone self-check failed: %s",
                     esp_err_to_name(stats.result));
            return;
        }
        if (stats.peak == 0 && stats.rms == 0.0) {
            ESP_LOGE(TAG,
                     "Microphone self-check FAILED: all-zero PCM on DIN=GPIO%d; check 3V3/GND/DIN and BCLK=GPIO%d WS=GPIO%d",
                     static_cast<int>(AUDIO_MIC_PIN_DATA),
                     static_cast<int>(AUDIO_MIC_PIN_BCLK),
                     static_cast<int>(AUDIO_MIC_PIN_WS));
            return;
        }
        ESP_LOGI(TAG,
                 "Microphone self-check PASS: samples=%lu rms=%.1f peak=%ld",
                 static_cast<unsigned long>(stats.samples), stats.rms,
                 static_cast<long>(stats.peak));
    }

    void SetAsrStreaming(bool streaming) {
        asr_streaming_.store(streaming, std::memory_order_release);
        ESP_LOGI(TAG, "%s",
                 streaming ? "ASR LISTENING: speak into the microphone now"
                           : "ASR STOPPED: transcription stream closed");
    }

    void ToggleAsr(bool& streaming) {
        if (!streaming) {
            if (agent_link_state() != AGENT_STATE_READY) {
                ESP_LOGW(TAG,
                         "ASR start ignored: connect the Agent Link App first");
                return;
            }
            const esp_err_t err = agent_link_asr_start("asr");
            if (err != ESP_OK) {
                ESP_LOGW(TAG,
                         "ASR start failed: %s; App must open audio channel PSM 0x0081",
                         esp_err_to_name(err));
                return;
            }
            streaming = true;
            SetAsrStreaming(true);
        } else {
            (void)agent_link_asr_end(true);
            streaming = false;
            SetAsrStreaming(false);
        }
    }

    void AsrLoop() {
        constexpr size_t kFrameSamples = AUDIO_SAMPLE_RATE / 50;  // 20 ms.
        const TickType_t kPoll = pdMS_TO_TICKS(20);
        const TickType_t kLongPress = pdMS_TO_TICKS(1000);
        int16_t pcm[kFrameSamples];
        bool streaming = false;
        bool was_pressed = false;
        bool long_press_fired = false;
        TickType_t press_tick = 0;

        MicrophoneHealthCheck();
        while (true) {
            const bool pressed = AsrButtonPressed();
            if (pressed && !was_pressed) {
                press_tick = xTaskGetTickCount();
                long_press_fired = false;
            } else if (pressed && was_pressed && !long_press_fired &&
                       (xTaskGetTickCount() - press_tick) >= kLongPress) {
                long_press_fired = true;
                ToggleAsr(streaming);
            }
            was_pressed = pressed;

            if (!streaming) {
                vTaskDelay(kPoll);
                continue;
            }
            if (agent_link_state() != AGENT_STATE_READY) {
                (void)agent_link_asr_end(false);
                streaming = false;
                SetAsrStreaming(false);
                ESP_LOGW(TAG, "ASR stopped because the Agent Link connection closed");
                continue;
            }

            size_t bytes_read = 0;
            const esp_err_t read_err = i2s_channel_read(
                mic_rx_, pcm, sizeof(pcm), &bytes_read, 1000);
            if (read_err != ESP_OK || bytes_read == 0) {
                ESP_LOGW(TAG, "Microphone ASR read failed: %s",
                         esp_err_to_name(read_err));
                continue;
            }
            const esp_err_t push_err = agent_link_asr_push(
                reinterpret_cast<const uint8_t*>(pcm), bytes_read);
            if (push_err != ESP_OK) {
                (void)agent_link_asr_end(false);
                streaming = false;
                SetAsrStreaming(false);
                ESP_LOGW(TAG, "ASR upload stopped: %s",
                         esp_err_to_name(push_err));
            }
        }
    }

    void ShowHello() {
        bool shown = false;
        if (lcd_.Ready()) {
            constexpr int kGlyphSize = 64;
            constexpr int kGlyphGap = 12;
            constexpr int kRowWidth = 3 * kGlyphSize + 2 * kGlyphGap;
            constexpr int kStartX = (DISPLAY_WIDTH - kRowWidth) / 2;
            constexpr int kStartY = 44;
            constexpr int kRowPitch = 88;
            static_assert(kRowWidth <= DISPLAY_WIDTH,
                          "startup title must fit the LCD width");
            static_assert(kStartY + kRowPitch + kGlyphSize <= DISPLAY_HEIGHT,
                          "startup title must fit the LCD height");
            lcd_.Clear(status_color::kBlack);
            for (int index = 0; index < 6; ++index) {
                const int row = index / 3;
                const int col = index % 3;
                lcd_.DrawMonoGlyph16(
                    kStartX + col * (kGlyphSize + kGlyphGap),
                    kStartY + row * kRowPitch, kStartupTitleGlyphs[index],
                    kGlyphSize, row == 0 ? status_color::kCyan
                                         : status_color::kYellow);
            }
            shown = lcd_.Flush() == ESP_OK;
            if (shown) {
                ESP_LOGI(TAG, "Startup title shown: 食鲜生冰箱贴");
            }
        }
        if (shown) vTaskDelay(pdMS_TO_TICKS(2000));
    }

    esp_err_t InitCamera() {
        if (!sensor_i2c_bus_) {
            ESP_LOGE(TAG, "Camera unavailable because shared I2C is not ready");
            return ESP_ERR_INVALID_STATE;
        }
        camera_config_t cfg = {};
        cfg.pin_pwdn = CAM_PIN_PWDN;
        cfg.pin_reset = CAM_PIN_RESET;
        cfg.pin_xclk = CAM_PIN_XCLK;
        // Reuse the I2C1 bus created for VL53L0X instead of installing a
        // second driver on the fixed camera pins.
        cfg.pin_sccb_sda = -1;
        cfg.pin_sccb_scl = -1;
        cfg.sccb_i2c_port = SENSOR_I2C_PORT;
        cfg.pin_d7 = CAM_PIN_D7;
        cfg.pin_d6 = CAM_PIN_D6;
        cfg.pin_d5 = CAM_PIN_D5;
        cfg.pin_d4 = CAM_PIN_D4;
        cfg.pin_d3 = CAM_PIN_D3;
        cfg.pin_d2 = CAM_PIN_D2;
        cfg.pin_d1 = CAM_PIN_D1;
        cfg.pin_d0 = CAM_PIN_D0;
        cfg.pin_vsync = CAM_PIN_VSYNC;
        cfg.pin_href = CAM_PIN_HREF;
        cfg.pin_pclk = CAM_PIN_PCLK;
        cfg.xclk_freq_hz = CAM_XCLK_FREQ_HZ;
        cfg.ledc_timer = LEDC_TIMER_0;
        cfg.ledc_channel = LEDC_CHANNEL_0;
        cfg.pixel_format = PIXFORMAT_RGB565;
        cfg.frame_size = FRAMESIZE_240X240;
        // RGB565 with two buffers keeps I2S/DVP in continuous mode and starves
        // Wi-Fi on this non-PSRAM-DMA board. One buffer stops I2S after each
        // frame, matching the outside-board's proven upload model.
        cfg.fb_count = 1;
        cfg.fb_location = CAMERA_FB_IN_PSRAM;
        cfg.grab_mode = CAMERA_GRAB_WHEN_EMPTY;

        const esp_err_t err = esp_camera_init(&cfg);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "esp_camera_init failed: %s", esp_err_to_name(err));
            return err;
        }

        sensor_t* sensor = esp_camera_sensor_get();
        if (sensor) {
            ESP_LOGI(TAG, "camera sensor PID=0x%04x (GC2145 expected)",
                     sensor->id.PID);
            sensor->set_vflip(sensor, 0);
            sensor->set_hmirror(sensor, 0);
            RestartCaptureEngine(sensor);
        }
        ESP_LOGI(TAG, "camera ready (RGB565 240x240)");
        return ESP_OK;
    }

    static void RestartCaptureEngine(sensor_t* sensor) {
        if (!sensor || !sensor->set_reg) return;
        sensor->set_reg(sensor, 0xfe, 0xff, 0x00);
        vTaskDelay(pdMS_TO_TICKS(20));
        sensor->set_reg(sensor, 0xfe, 0xff, 0x10);
        vTaskDelay(pdMS_TO_TICKS(20));
        ESP_LOGI(TAG, "GC2145 capture engine restarted");
    }

    static void LockExposureWhiteBalance(sensor_t* sensor) {
        if (!sensor || !sensor->set_reg) return;
        sensor->set_reg(sensor, 0xfe, 0xff, 0x00);
        sensor->set_reg(sensor, 0xb6, 0x01, 0x00);
        sensor->set_reg(sensor, 0x82, 0x02, 0x00);
        ESP_LOGI(TAG, "GC2145 AEC/AWB locked after preview convergence");
    }

    void InitCaptureButton() {
        gpio_config_t cfg = {};
        cfg.pin_bit_mask = 1ULL << CAPTURE_BUTTON_PIN;
        cfg.mode = GPIO_MODE_INPUT;
        cfg.pull_up_en = GPIO_PULLUP_ENABLE;
        cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
        cfg.intr_type = GPIO_INTR_DISABLE;
        const esp_err_t err = gpio_config(&cfg);
        if (err == ESP_OK) {
            ESP_LOGI(TAG,
                     "Camera button ready: GPIO%d to GND, internal pull-up, active LOW",
                     static_cast<int>(CAPTURE_BUTTON_PIN));
        } else {
            ESP_LOGE(TAG, "Camera button init failed: %s", esp_err_to_name(err));
        }
    }

    void RegisterCaptureEndpoint() {
        static const agent_link_io_desc_t desc = {
            .id = "camera0",
            .dir = AGENT_IO_OUT,
            .kind = "camera.capture",
            .value = AGENT_VAL_BOOL,
            .unit = nullptr,
            .desc = "Capture a still image and upload it to the Agent Link App",
            .range_min = 0.0f,
            .range_max = 1.0f,
            .rate_hz = 0,
            .args_schema = nullptr,
            .display_name = "Camera Snapshot",
            .audience = AGENT_AUD_AI,
            .enum_json = nullptr,
            .default_json = nullptr,
            .event = AGENT_EVT_PERIODIC,
        };
        const esp_err_t err = agent_link_register_io(
            &desc, &FridgeInsideBoard::OnCaptureCommand, this);
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "camera0 endpoint registered");
        } else {
            ESP_LOGE(TAG, "camera0 endpoint registration failed: %s",
                     esp_err_to_name(err));
        }
    }

    static void OnCaptureCommand(const char*, const uint8_t*, size_t,
                                 void* context) {
        auto* self = static_cast<FridgeInsideBoard*>(context);
        if (!self) return;
        self->RequestSnapshot(kCaptureApp, "App");
    }

    void InitCameraFeature() {
        if (InitCamera() != ESP_OK) {
            ESP_LOGW(TAG, "Camera unavailable; LCD sensor dashboard remains active");
            return;
        }
        InitCaptureButton();
        if (xTaskCreate(&CameraTaskEntry, "cam_preview", 6144, this, 5,
                        &camera_task_) != pdPASS) {
            ESP_LOGE(TAG, "Camera preview task allocation failed");
            (void)esp_camera_deinit();
            return;
        }
        vision_queue_ = xQueueCreate(kVisionQueueDepth, sizeof(VisionJob));
        if (!vision_queue_ ||
            xTaskCreateWithCaps(
                &VisionUploadTaskEntry, "vision_upload", 8192, this, 4,
                &vision_upload_task_,
                MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT) != pdPASS) {
            if (vision_queue_) {
                vQueueDelete(vision_queue_);
                vision_queue_ = nullptr;
            }
            ESP_LOGE(TAG,
                     "Vision upload task unavailable; preview remains enabled");
        } else {
            ESP_LOGI(TAG,
                     "Vision upload queue ready (depth=%u, camera pauses during HTTP)",
                     static_cast<unsigned>(kVisionQueueDepth));
        }
        camera_ready_ = true;
        RegisterCaptureEndpoint();
    }

    void RequestSnapshot(uint32_t reason, const char* reason_text) {
        capture_requests_.fetch_or(reason, std::memory_order_release);
        ESP_LOGI(TAG, "snapshot requested (%s)", reason_text);
    }

    static bool ShouldRetryVision(esp_err_t err, int http_status) {
        if (err == ESP_OK) return false;
        if (http_status == 408 || http_status == 429) return true;
        return http_status == 0 || http_status >= 500;
    }

    void SendSnapshot(camera_fb_t* frame, uint32_t reasons) {
        const char* backend_trigger = nullptr;
        if ((reasons & kCaptureDoorClosed) != 0) {
            backend_trigger = "door";
        } else if ((reasons & kCapturePeriodic) != 0) {
            backend_trigger = "schedule";
        }

        if (backend_trigger && !Board1NetworkAgentOnline()) {
            capture_requests_.fetch_or(
                reasons & (kCaptureDoorClosed | kCapturePeriodic),
                std::memory_order_release);
            vision_retry_not_before_ =
                xTaskGetTickCount() + pdMS_TO_TICKS(5000);
            ESP_LOGW(TAG, "B1_VISION backend offline; retained latest %s job",
                     backend_trigger);
            return;
        }

        const bool door_capture =
            (reasons & kCaptureDoorClosed) != 0;
        if (door_capture) {
            const esp_err_t beep_err = PlayCaptureBeep();
            ESP_LOGI(TAG, "B1_AUDIO door capture beep result=%s",
                     esp_err_to_name(beep_err));
        }

        uint8_t* jpeg = nullptr;
        size_t jpeg_bytes = 0;
        if (!frame2jpg(frame, 80, &jpeg, &jpeg_bytes)) {
            ESP_LOGE(TAG, "snapshot JPEG encoding failed");
            return;
        }

        esp_err_t err = ESP_OK;
        if (backend_trigger) {
            const VisionJob job = {
                .jpeg = jpeg,
                .jpeg_bytes = jpeg_bytes,
                .door_capture = door_capture,
            };
            if (vision_queue_ &&
                xQueueSend(vision_queue_, &job, 0) == pdTRUE) {
                ESP_LOGI(TAG,
                         "B1_VISION queued trigger=%s bytes=%u pending=%u",
                         backend_trigger, static_cast<unsigned>(jpeg_bytes),
                         static_cast<unsigned>(
                             uxQueueMessagesWaiting(vision_queue_)));
                jpeg = nullptr;  // Ownership moves to VisionUploadLoop.
            } else {
                err = ESP_ERR_NO_MEM;
                ESP_LOGW(TAG,
                         "B1_VISION queue full/unavailable; dropped trigger=%s bytes=%u",
                         backend_trigger, static_cast<unsigned>(jpeg_bytes));
            }
        } else {
            err = agent_link_send_image(
                jpeg, jpeg_bytes, AGENT_IMG_JPEG,
                static_cast<uint16_t>(frame->width),
                static_cast<uint16_t>(frame->height));
            ESP_LOGI(TAG,
                     "snapshot: %ux%u -> %uB JPEG, triggers=0x%02lx, BLE send=%s",
                     static_cast<unsigned>(frame->width),
                     static_cast<unsigned>(frame->height),
                     static_cast<unsigned>(jpeg_bytes),
                     static_cast<unsigned long>(reasons), esp_err_to_name(err));
        }
        free(jpeg);
    }

    static void VisionUploadTaskEntry(void* arg) {
        static_cast<FridgeInsideBoard*>(arg)->VisionUploadLoop();
    }

    void VisionUploadLoop() {
        while (true) {
            VisionJob job = {};
            if (!vision_queue_ ||
                xQueueReceive(vision_queue_, &job, portMAX_DELAY) != pdTRUE) {
                vTaskDelay(pdMS_TO_TICKS(100));
                continue;
            }
            if (!job.jpeg || job.jpeg_bytes == 0) continue;

            const char* trigger = job.door_capture ? "door" : "schedule";
            char request_id[64] = {};
            Board1AgentMakeRequestId(request_id, sizeof(request_id));
            Board1HttpResult result = {};
            esp_err_t err = ESP_FAIL;
            const int64_t started_us = esp_timer_get_time();
            Board1AgentSetVisionUploadActive(true);
            vision_upload_active_.store(true, std::memory_order_release);
            for (unsigned attempt = 0;
                 attempt < BACKEND_VISION_RETRY_ATTEMPTS; ++attempt) {
                err = Board1AgentPostVision(trigger, request_id, job.jpeg,
                                            job.jpeg_bytes, &result);
                if (err == ESP_OK ||
                    !ShouldRetryVision(err, result.http_status) ||
                    attempt + 1U >= BACKEND_VISION_RETRY_ATTEMPTS) {
                    break;
                }
                const uint32_t delay_ms =
                    BACKEND_VISION_RETRY_BASE_MS << attempt;
                ESP_LOGW(TAG,
                         "B1_VISION retry trigger=%s attempt=%u http=%d result=%s",
                         trigger, attempt + 1U, result.http_status,
                         esp_err_to_name(err));
                vTaskDelay(pdMS_TO_TICKS(delay_ms));
            }
            vision_upload_active_.store(false, std::memory_order_release);
            Board1AgentSetVisionUploadActive(false);
            const uint32_t elapsed_ms = static_cast<uint32_t>(
                (esp_timer_get_time() - started_us) / 1000);
            ESP_LOGI(TAG,
                     "B1_VISION upload trigger=%s bytes=%u http=%d json_ok=%d result=%s elapsed=%ums",
                     trigger, static_cast<unsigned>(job.jpeg_bytes),
                     result.http_status, result.response_ok ? 1 : 0,
                     esp_err_to_name(err), static_cast<unsigned>(elapsed_ms));

            free(job.jpeg);
            if (job.door_capture && err == ESP_OK) {
                PlayCaptureCompleteAnnouncement();
            }
        }
    }

    static void CameraTaskEntry(void* arg) {
        static_cast<FridgeInsideBoard*>(arg)->CameraLoop();
    }

    esp_err_t DrawCameraStatusBar() {
        if (DISPLAY_HEIGHT <= 240) {
            // The real panel is 240x240 and the GC2145 preview consumes the
            // complete display. There is no separate 80-row status area.
            return ESP_OK;
        }
        SensorState snapshot = {};
        taskENTER_CRITICAL(&state_mux_);
        snapshot = state_;
        taskEXIT_CRITICAL(&state_mux_);

        char line[40] = {};
        lcd_.FillRect(0, 240, DISPLAY_WIDTH, 80, status_color::kBlack);
        if (snapshot.environment_valid) {
            snprintf(line, sizeof line, "T:%.1fC H:%.1f%%",
                     snapshot.temperature, snapshot.humidity);
        } else {
            snprintf(line, sizeof line, "T:WAIT H:WAIT");
        }
        lcd_.DrawText(4, 243, line, 1, status_color::kCyan);

        snprintf(line, sizeof line,
                 snapshot.light_valid ? "LIGHT:%u" : "LIGHT:WAIT",
                 static_cast<unsigned>(snapshot.light_raw));
        lcd_.DrawText(4, 258, line, 1, status_color::kYellow);
        if (snapshot.pressure_valid) {
            snprintf(line, sizeof line, "P:%.1fhPa", snapshot.pressure_hpa);
        } else {
            snprintf(line, sizeof line, "P:WAIT");
        }
        lcd_.DrawText(118, 258, line, 1, status_color::kYellow);

        if (snapshot.distance_valid) {
            snprintf(line, sizeof line, "DIST:%umm",
                     static_cast<unsigned>(snapshot.distance_mm));
        } else {
            snprintf(line, sizeof line,
                     snapshot.distance_sampled ? "DIST:OOR" : "DIST:WAIT");
        }
        lcd_.DrawText(118, 273, line, 1,
                      snapshot.distance_valid ? status_color::kCyan
                                              : status_color::kWhite);
        snprintf(line, sizeof line, "DOOR:%s",
                 DoorStateText(snapshot.door_light_state));
        lcd_.DrawText(4, 273, line, 1,
                      snapshot.door_light_state == DoorLightState::kOpen
                          ? status_color::kRed : status_color::kGreen);

        const bool listening =
            asr_streaming_.load(std::memory_order_acquire);
        lcd_.DrawText(4, 288,
                      listening ? "ASR:LISTENING" : "ASR:HOLD BOOT 1S",
                      1, listening ? status_color::kGreen
                                   : status_color::kWhite);
        lcd_.DrawText(4, 303, "PHOTO:60S + LIGHT EDGE", 1,
                      status_color::kWhite);
        return lcd_.FlushRows(240, 80);
    }

    void CameraLoop() {
        ESP_LOGI(TAG, "preview loop started");
        uint32_t frames = 0;
        unsigned lcd_failures = 0;
        bool button_was_pressed = false;
        bool exposure_locked = false;
        bool schedule_pending = false;
        TickType_t last_periodic_capture = xTaskGetTickCount();
        while (true) {
            // With CAMERA_GRAB_WHEN_EMPTY, not dequeuing frames lets the DVP
            // engine stop after both buffers fill. Hold the last good LCD frame
            // while HTTP owns Wi-Fi, then resume preview after the response.
            if (vision_upload_active_.load(std::memory_order_acquire)) {
                vTaskDelay(pdMS_TO_TICKS(20));
                continue;
            }
            camera_fb_t* frame = esp_camera_fb_get();
            if (!frame) {
                ESP_LOGW(TAG, "camera frame acquisition failed");
                vTaskDelay(pdMS_TO_TICKS(10));
                continue;
            }

#if CAMERA_MASK_TOP_ROWS > 0
            if (frame->height > CAMERA_MASK_TOP_ROWS) {
                auto* bytes = static_cast<uint8_t*>(frame->buf);
                const size_t row_bytes = static_cast<size_t>(frame->width) * 2U;
                for (int row = 0; row < CAMERA_MASK_TOP_ROWS; ++row) {
                    memcpy(bytes + static_cast<size_t>(row) * row_bytes,
                           bytes + static_cast<size_t>(CAMERA_MASK_TOP_ROWS) *
                                       row_bytes,
                           row_bytes);
                }
            }
#endif

            const bool button_pressed =
                gpio_get_level(CAPTURE_BUTTON_PIN) ==
                CAPTURE_BUTTON_ACTIVE_LEVEL;
            if (button_pressed && !button_was_pressed) {
                RequestSnapshot(kCaptureButton, "GPIO3 button");
            }
            button_was_pressed = button_pressed;

            const TickType_t now = xTaskGetTickCount();
            if ((now - last_periodic_capture) >=
                pdMS_TO_TICKS(CAMERA_PERIODIC_CAPTURE_MS)) {
                last_periodic_capture = now;
                schedule_pending = true;
                ESP_LOGI(TAG, "B1_VISION schedule job pending");
            }

            DoorLightState door_state = DoorLightState::kUnknown;
            taskENTER_CRITICAL(&state_mux_);
            door_state = state_.door_light_state;
            taskEXIT_CRITICAL(&state_mux_);
            if (schedule_pending && door_state == DoorLightState::kClosed) {
                RequestSnapshot(kCapturePeriodic, "60-second timer, door closed");
                schedule_pending = false;
            }

            uint32_t capture_reasons = 0;
            if (now >= vision_retry_not_before_) {
                capture_reasons =
                    capture_requests_.exchange(0, std::memory_order_acq_rel);
            }
            if ((capture_reasons & kCaptureDoorClosed) != 0) {
                // A completed door cycle is more current than a queued schedule.
                capture_reasons &= ~kCapturePeriodic;
                schedule_pending = false;
            }
            if (capture_reasons != 0) {
                SendSnapshot(frame, capture_reasons);
            }

#if CAMERA_RGB565_BYTE_SWAP
            auto* pixels = reinterpret_cast<uint16_t*>(frame->buf);
            for (size_t i = 0; i < frame->len / 2U; ++i) {
                pixels[i] = __builtin_bswap16(pixels[i]);
            }
#endif

            if (lcd_.Ready()) {
                const esp_err_t err = lcd_.DrawRgb565Bitmap(
                    0, 0, static_cast<uint16_t>(frame->width),
                    static_cast<uint16_t>(frame->height), frame->buf);
                if (err == ESP_OK) {
                    lcd_failures = 0;
                } else if (++lcd_failures == 1 || lcd_failures % 50 == 0) {
                    ESP_LOGW(TAG, "Camera LCD preview failed (%u): %s",
                             lcd_failures, esp_err_to_name(err));
                }
            }
            esp_camera_fb_return(frame);

            ++frames;
            if (lcd_.Ready() && frames % 10 == 0) {
                const esp_err_t status_err = DrawCameraStatusBar();
                if (status_err != ESP_OK) {
                    ESP_LOGW(TAG, "Camera status bar refresh failed: %s",
                             esp_err_to_name(status_err));
                }
            }
            if (!exposure_locked && frames >= 50) {
                LockExposureWhiteBalance(esp_camera_sensor_get());
                exposure_locked = true;
            }
            vTaskDelay(pdMS_TO_TICKS(CAMERA_PREVIEW_PERIOD_MS));
        }
    }

    void InitAdcSensors() {
        adc_unit_t light_unit = ADC_UNIT_1;
        ESP_ERROR_CHECK(adc_oneshot_io_to_channel(static_cast<int>(LIGHT_SENSOR_PIN),
                                                  &light_unit, &light_adc_channel_));

        adc_unit_t smoke_unit = ADC_UNIT_1;
        ESP_ERROR_CHECK(adc_oneshot_io_to_channel(static_cast<int>(SMOKE_SENSOR_AO_PIN),
                                                  &smoke_unit, &smoke_adc_channel_));

        const adc_oneshot_unit_init_cfg_t light_unit_cfg = {
            .unit_id = light_unit,
            .clk_src = ADC_RTC_CLK_SRC_DEFAULT,
            .ulp_mode = ADC_ULP_MODE_DISABLE,
        };
        ESP_ERROR_CHECK(adc_oneshot_new_unit(&light_unit_cfg, &light_adc_));

        if (smoke_unit == light_unit) {
            smoke_adc_ = light_adc_;
        } else {
            const adc_oneshot_unit_init_cfg_t smoke_unit_cfg = {
                .unit_id = smoke_unit,
                .clk_src = ADC_RTC_CLK_SRC_DEFAULT,
                .ulp_mode = ADC_ULP_MODE_DISABLE,
            };
            ESP_ERROR_CHECK(adc_oneshot_new_unit(&smoke_unit_cfg, &smoke_adc_));
        }

        const adc_oneshot_chan_cfg_t channel_cfg = {
            .atten = ADC_ATTEN_DB_12,
            .bitwidth = ADC_BITWIDTH_DEFAULT,
        };
        ESP_ERROR_CHECK(adc_oneshot_config_channel(light_adc_, light_adc_channel_,
                                                   &channel_cfg));
        ESP_ERROR_CHECK(adc_oneshot_config_channel(smoke_adc_, smoke_adc_channel_,
                                                   &channel_cfg));
        ESP_LOGI(TAG, "Light sensor AO ready on GPIO%d (ADC%d channel %d)",
                 static_cast<int>(LIGHT_SENSOR_PIN),
                 static_cast<int>(light_unit) + 1,
                 static_cast<int>(light_adc_channel_));
        ESP_LOGI(TAG, "Smoke sensor AO ready on GPIO%d (ADC%d channel %d)",
                 static_cast<int>(SMOKE_SENSOR_AO_PIN),
                 static_cast<int>(smoke_unit) + 1,
                 static_cast<int>(smoke_adc_channel_));
    }

    void RegisterIo() {
        static const agent_link_io_desc_t pressure = {
            .id = "pres0", .dir = AGENT_IO_IN, .kind = "pressure",
            .value = AGENT_VAL_F32, .unit = "hPa",
            .desc = "atmospheric pressure (SPL07)",
            .range_min = 300.0f, .range_max = 1100.0f, .rate_hz = 1,
            .args_schema = nullptr, .display_name = "Fridge air pressure",
            .audience = AGENT_AUD_AI, .enum_json = nullptr,
            .default_json = nullptr, .event = AGENT_EVT_PERIODIC,
        };
        static const agent_link_io_desc_t temp = {
            .id = "temp0", .dir = AGENT_IO_IN, .kind = "temperature",
            .value = AGENT_VAL_F32, .unit = "C", .desc = "fridge temperature (SHT30)",
            .range_min = -40.0f, .range_max = 125.0f, .rate_hz = 1, .args_schema = nullptr,
            .display_name = "Fridge temperature", .audience = AGENT_AUD_AI,
            .enum_json = nullptr, .default_json = nullptr, .event = AGENT_EVT_PERIODIC,
        };
        static const agent_link_io_desc_t hum = {
            .id = "hum0", .dir = AGENT_IO_IN, .kind = "humidity",
            .value = AGENT_VAL_F32, .unit = "%RH", .desc = "fridge relative humidity (SHT30)",
            .range_min = 0.0f, .range_max = 100.0f, .rate_hz = 1, .args_schema = nullptr,
            .display_name = "Fridge humidity", .audience = AGENT_AUD_AI,
            .enum_json = nullptr, .default_json = nullptr, .event = AGENT_EVT_PERIODIC,
        };
        static const agent_link_io_desc_t light = {
            .id = "light0", .dir = AGENT_IO_IN, .kind = "light",
            .value = AGENT_VAL_U16, .unit = "raw",
            .desc = "uncalibrated 12-bit light sensor ADC reading on GPIO14",
            .range_min = 0.0f, .range_max = 4095.0f, .rate_hz = 1,
            .args_schema = nullptr, .display_name = "Light sensor raw value",
            .audience = AGENT_AUD_AI, .enum_json = nullptr, .default_json = nullptr,
            .event = AGENT_EVT_PERIODIC,
        };
        static const agent_link_io_desc_t smoke_raw = {
            .id = "smoke_raw0", .dir = AGENT_IO_IN, .kind = "smoke",
            .value = AGENT_VAL_U16, .unit = "raw",
            .desc = "uncalibrated 12-bit smoke/gas sensor ADC reading on GPIO1",
            .range_min = 0.0f, .range_max = 4095.0f, .rate_hz = 1,
            .args_schema = nullptr, .display_name = "Smoke sensor raw value",
            .audience = AGENT_AUD_AI, .enum_json = nullptr, .default_json = nullptr,
            .event = AGENT_EVT_PERIODIC,
        };
        static const agent_link_io_desc_t distance = {
            .id = "distance0", .dir = AGENT_IO_IN, .kind = "distance",
            .value = AGENT_VAL_U16, .unit = "mm",
            .desc = "VL53L0X time-of-flight distance on shared I2C GPIO4/GPIO5",
            .range_min = 0.0f, .range_max = 2000.0f, .rate_hz = 4,
            .args_schema = nullptr, .display_name = "VL53L0X distance",
            .audience = AGENT_AUD_AI, .enum_json = nullptr, .default_json = nullptr,
            .event = AGENT_EVT_PERIODIC,
        };
        static const agent_link_io_desc_t pir = {
            .id = "pir0", .dir = AGENT_IO_IN, .kind = "pir.motion",
            .value = AGENT_VAL_BOOL, .unit = nullptr,
            .desc = "PIR motion detector on GPIO46; true means OUT is HIGH",
            .range_min = 0.0f, .range_max = 1.0f, .rate_hz = 10,
            .args_schema = nullptr, .display_name = "PIR motion",
            .audience = AGENT_AUD_AI, .enum_json = nullptr, .default_json = nullptr,
            .event = AGENT_EVT_ON_CHANGE,
        };
        if (spl07_ready_) {
            ESP_ERROR_CHECK(agent_link_register_io(&pressure, nullptr, nullptr));
        }
        if (sht_ready_) {
            ESP_ERROR_CHECK(agent_link_register_io(&temp, nullptr, nullptr));
            ESP_ERROR_CHECK(agent_link_register_io(&hum, nullptr, nullptr));
        }
        ESP_ERROR_CHECK(agent_link_register_io(&light, nullptr, nullptr));
        ESP_ERROR_CHECK(agent_link_register_io(&smoke_raw, nullptr, nullptr));
        ESP_ERROR_CHECK(agent_link_register_io(&distance, nullptr, nullptr));
        ESP_ERROR_CHECK(agent_link_register_io(&pir, nullptr, nullptr));
    }

    static void SensorTaskEntry(void* arg) {
        static_cast<FridgeInsideBoard*>(arg)->SensorLoop();
    }

    static void SensorReporterTaskEntry(void* arg) {
        static_cast<FridgeInsideBoard*>(arg)->SensorReporterLoop();
    }

    static void AnalogTaskEntry(void* arg) {
        static_cast<FridgeInsideBoard*>(arg)->AnalogLoop();
    }

    static void PirTaskEntry(void* arg) {
        static_cast<FridgeInsideBoard*>(arg)->PirLoop();
    }

    static void DistanceTaskEntry(void* arg) {
        static_cast<FridgeInsideBoard*>(arg)->DistanceLoop();
    }

    static void DisplayTaskEntry(void* arg) {
        static_cast<FridgeInsideBoard*>(arg)->DisplayLoop();
    }

    void AnalogLoop() {
        unsigned light_failures = 0;
        unsigned smoke_failures = 0;
        while (true) {
            int light_raw = 0;
            const esp_err_t light_err = adc_oneshot_read(light_adc_, light_adc_channel_,
                                                         &light_raw);
            if (light_err == ESP_OK) {
                light_failures = 0;
                const uint16_t value = static_cast<uint16_t>(light_raw);
                ESP_LOGI(TAG, "light raw = %u (GPIO%d)",
                         static_cast<unsigned>(value),
                         static_cast<int>(LIGHT_SENSOR_PIN));
                (void)agent_link_push_reading("light0", &value, sizeof value);
                taskENTER_CRITICAL(&state_mux_);
                state_.light_raw = value;
                state_.light_valid = true;
                state_.light_sampled = true;
                taskEXIT_CRITICAL(&state_mux_);

                const DoorLightState next_state =
                    ClassifyDoorLight(value, door_light_state_);
                if (next_state != door_light_state_) {
                    const DoorLightState previous = door_light_state_;
                    door_light_state_ = next_state;
                    taskENTER_CRITICAL(&state_mux_);
                    state_.door_light_state = next_state;
                    taskEXIT_CRITICAL(&state_mux_);
                    ESP_LOGI(TAG, "fridge door light state: %s -> %s (raw=%u)",
                             DoorStateText(previous), DoorStateText(next_state),
                             static_cast<unsigned>(value));
                    if (previous == DoorLightState::kOpen &&
                               next_state == DoorLightState::kClosed) {
                        RequestSnapshot(kCaptureDoorClosed,
                                        "door closed: light high-to-low");
                    }
                }
            } else {
                ++light_failures;
                if (light_failures == 1 || light_failures % 10 == 0) {
                    ESP_LOGW(TAG, "Light ADC read failed (%u): %s", light_failures,
                             esp_err_to_name(light_err));
                }
                taskENTER_CRITICAL(&state_mux_);
                state_.light_valid = false;
                state_.light_sampled = true;
                taskEXIT_CRITICAL(&state_mux_);
            }

            int smoke_raw = 0;
            const esp_err_t smoke_err = adc_oneshot_read(smoke_adc_, smoke_adc_channel_,
                                                         &smoke_raw);
            if (smoke_err == ESP_OK) {
                smoke_failures = 0;
                const uint16_t value = static_cast<uint16_t>(smoke_raw);
                ESP_LOGI(TAG, "smoke raw = %u (AO GPIO%d; DO disconnected)",
                         static_cast<unsigned>(value),
                         static_cast<int>(SMOKE_SENSOR_AO_PIN));
                (void)agent_link_push_reading("smoke_raw0", &value, sizeof value);
                taskENTER_CRITICAL(&state_mux_);
                state_.smoke_raw = value;
                state_.smoke_valid = true;
                state_.smoke_sampled = true;
                taskEXIT_CRITICAL(&state_mux_);
            } else {
                ++smoke_failures;
                if (smoke_failures == 1 || smoke_failures % 10 == 0) {
                    ESP_LOGW(TAG, "Smoke ADC read failed (%u): %s", smoke_failures,
                             esp_err_to_name(smoke_err));
                }
                taskENTER_CRITICAL(&state_mux_);
                state_.smoke_valid = false;
                state_.smoke_sampled = true;
                taskEXIT_CRITICAL(&state_mux_);
            }
            vTaskDelay(pdMS_TO_TICKS(LIGHT_SAMPLE_PERIOD_MS));
        }
    }

    void PirLoop() {
        bool sampled = false;
        bool previous_motion = false;
        while (true) {
            const bool motion =
                gpio_get_level(PIR_SENSOR_PIN) == PIR_SENSOR_ACTIVE_LEVEL;
            taskENTER_CRITICAL(&state_mux_);
            state_.pir_motion = motion;
            state_.pir_sampled = true;
            taskEXIT_CRITICAL(&state_mux_);

            if (!sampled || motion != previous_motion) {
                const uint8_t value = motion ? 1U : 0U;
                ESP_LOGI(TAG, "PIR GPIO%d = %s",
                         static_cast<int>(PIR_SENSOR_PIN),
                         motion ? "MOTION" : "clear");
                (void)agent_link_push_reading("pir0", &value, sizeof value);
                previous_motion = motion;
                sampled = true;
            }
            vTaskDelay(pdMS_TO_TICKS(PIR_SAMPLE_PERIOD_MS));
        }
    }

    void DistanceLoop() {
        unsigned failures = 0;
        unsigned invalid_samples = 0;
        while (true) {
            vl53l0x_data_t data = {};
            const esp_err_t err = vl53l0x_single_measure(distance_sensor_, &data);
            if (err == ESP_OK) {
                failures = 0;
                taskENTER_CRITICAL(&state_mux_);
                state_.distance_mm = data.distance_mm;
                state_.distance_status = data.range_status;
                state_.distance_valid = data.valid;
                state_.distance_sampled = true;
                taskEXIT_CRITICAL(&state_mux_);

                if (data.valid) {
                    invalid_samples = 0;
                    const uint16_t value = data.distance_mm;
                    ESP_LOGI(TAG, "distance = %u mm (status=%u %s)",
                             static_cast<unsigned>(value),
                             static_cast<unsigned>(data.range_status),
                             vl53l0x_range_status_str(data.range_status));
                    (void)agent_link_push_reading("distance0", &value,
                                                  sizeof value);
                } else {
                    ++invalid_samples;
                    if (invalid_samples == 1 || invalid_samples % 10 == 0) {
                        ESP_LOGW(TAG,
                                 "distance invalid (%u): %u mm, status=%u (%s), signal=%.3f ambient=%.3f MCPS",
                                 invalid_samples,
                                 static_cast<unsigned>(data.distance_mm),
                                 static_cast<unsigned>(data.range_status),
                                 vl53l0x_range_status_str(data.range_status),
                                 data.signal_rate_mcps, data.ambient_rate_mcps);
                    }
                }
            } else {
                ++failures;
                if (failures == 1 || failures % 10 == 0) {
                    ESP_LOGW(TAG, "VL53L0X ranging failed (%u): %s", failures,
                             esp_err_to_name(err));
                }
                taskENTER_CRITICAL(&state_mux_);
                state_.distance_valid = false;
                state_.distance_sampled = true;
                taskEXIT_CRITICAL(&state_mux_);
            }
            vTaskDelay(pdMS_TO_TICKS(VL53L0X_SAMPLE_PERIOD_MS));
        }
    }

    void DisplayLoop() {
        unsigned lcd_failures = 0;
        while (true) {
            SensorState snapshot = {};
            taskENTER_CRITICAL(&state_mux_);
            snapshot = state_;
            taskEXIT_CRITICAL(&state_mux_);

            char line[32] = {};
            if (lcd_.Ready() && !camera_ready_) {
                lcd_.Clear(status_color::kDarkBlue);
                lcd_.FillRect(0, 0, DISPLAY_WIDTH, 32, status_color::kBlack);
                lcd_.DrawText(30, 8, "FRIDGE INSIDE", 2, status_color::kCyan);
                lcd_.FillRect(8, 34, DISPLAY_WIDTH - 16, 2,
                              status_color::kBlue);

                snprintf(line, sizeof line, snapshot.environment_valid ? "TEMP  %5.1f C"
                                                                       : "TEMP  WAIT",
                         snapshot.temperature);
                lcd_.DrawText(12, 44, line, 2, status_color::kWhite);
                snprintf(line, sizeof line, snapshot.environment_valid ? "HUM   %5.1f %%"
                                                                       : "HUM   WAIT",
                         snapshot.humidity);
                lcd_.DrawText(12, 70, line, 2, status_color::kWhite);
                if (snapshot.pressure_valid) {
                    snprintf(line, sizeof line, "PRESS %7.2f hPa",
                             snapshot.pressure_hpa);
                } else {
                    snprintf(line, sizeof line, "PRESS WAIT");
                }
                lcd_.DrawText(12, 96, line, 2, status_color::kYellow);
                snprintf(line, sizeof line, snapshot.light_valid ? "LIGHT RAW %4u"
                                                                  : "LIGHT RAW WAIT",
                         static_cast<unsigned>(snapshot.light_raw));
                lcd_.DrawText(12, 122, line, 2, status_color::kYellow);

                snprintf(line, sizeof line, "DOOR  %s",
                         DoorStateText(snapshot.door_light_state));
                lcd_.DrawText(12, 148, line, 2,
                              snapshot.door_light_state == DoorLightState::kOpen
                                  ? status_color::kRed : status_color::kGreen);
                lcd_.DrawText(12, 176, "PHOTO EVERY 60 SEC", 2,
                              status_color::kCyan);

                lcd_.DrawText(12, 202, "ENV I2C SDA4 SCL5", 1,
                               status_color::kWhite);
                lcd_.DrawText(12, 216, "LIGHT AO14 BTN3", 1,
                               status_color::kWhite);
                const bool asr_listening =
                    asr_streaming_.load(std::memory_order_acquire);
                lcd_.DrawText(12, 230,
                              asr_listening ? "ASR: LISTENING"
                                            : "ASR: HOLD BOOT 1S",
                              1, asr_listening ? status_color::kGreen
                                               : status_color::kWhite);

                const esp_err_t err = lcd_.Flush();
                if (err == ESP_OK) {
                    lcd_failures = 0;
                } else if (++lcd_failures == 1 || lcd_failures % 10 == 0) {
                    ESP_LOGW(TAG, "LCD refresh failed (%u): %s", lcd_failures,
                             esp_err_to_name(err));
                }
            }

            vTaskDelay(pdMS_TO_TICKS(DISPLAY_REFRESH_PERIOD_MS));
        }
    }

    void SensorLoop() {
        unsigned pressure_failures = 0;
        unsigned climate_failures = 0;
        while (true) {
            if (spl07_ready_) {
                float pressure_pa = 0.0f;
                const esp_err_t err = spl07_.Read(&pressure_pa, nullptr);
                if (err == ESP_OK) {
                    pressure_failures = 0;
                    const float pressure_hpa = pressure_pa / 100.0f;
                    ESP_LOGI(TAG, "pressure = %.2f hPa", pressure_hpa);
                    (void)agent_link_push_reading("pres0", &pressure_hpa,
                                                  sizeof pressure_hpa);
                    taskENTER_CRITICAL(&state_mux_);
                    state_.pressure_hpa = pressure_hpa;
                    state_.pressure_valid = true;
                    taskEXIT_CRITICAL(&state_mux_);
                } else {
                    ++pressure_failures;
                    if (pressure_failures == 1 || pressure_failures % 10 == 0) {
                        ESP_LOGW(TAG, "SPL07 read failed (%u): %s",
                                 pressure_failures, esp_err_to_name(err));
                    }
                    taskENTER_CRITICAL(&state_mux_);
                    state_.pressure_valid = false;
                    taskEXIT_CRITICAL(&state_mux_);
                }
            }

            if (sht_ready_) {
                float temperature = 0.0f;
                float humidity = 0.0f;
                const esp_err_t err = sht_.Read(&temperature, &humidity);
                if (err == ESP_OK) {
                    climate_failures = 0;
                    ESP_LOGI(TAG, "temperature = %.2f C, humidity = %.2f %%RH",
                             temperature, humidity);
                    (void)agent_link_push_reading("temp0", &temperature,
                                                  sizeof temperature);
                    (void)agent_link_push_reading("hum0", &humidity,
                                                  sizeof humidity);
                    taskENTER_CRITICAL(&state_mux_);
                    state_.temperature = temperature;
                    state_.humidity = humidity;
                    state_.environment_valid = true;
                    ++state_.environment_revision;
                    taskEXIT_CRITICAL(&state_mux_);
                } else {
                    ++climate_failures;
                    if (climate_failures == 1 || climate_failures % 10 == 0) {
                        ESP_LOGW(TAG, "SHT30 read failed (%u): %s",
                                 climate_failures, esp_err_to_name(err));
                    }
                    taskENTER_CRITICAL(&state_mux_);
                    state_.environment_valid = false;
                    taskEXIT_CRITICAL(&state_mux_);
                }
            }
            vTaskDelay(pdMS_TO_TICKS(ENV_SENSOR_SAMPLE_PERIOD_MS));
        }
    }

    void SensorReporterLoop() {
        TickType_t last_sensor_success = 0;
        TickType_t sensor_retry_not_before = 0;
        TickType_t last_light_success = 0;
        TickType_t light_retry_not_before = 0;
        DoorLightState last_reported_light_state = DoorLightState::kUnknown;
        while (true) {
            SensorState snapshot = {};
            taskENTER_CRITICAL(&state_mux_);
            snapshot = state_;
            taskEXIT_CRITICAL(&state_mux_);

            const TickType_t now = xTaskGetTickCount();
            if (Board1NetworkAgentOnline()) {
                if (vision_upload_active_.load(std::memory_order_acquire)) {
                    vTaskDelay(pdMS_TO_TICKS(100));
                    continue;
                }
                const bool light_state_changed =
                    snapshot.door_light_state != last_reported_light_state;
                const bool light_due = light_state_changed ||
                    last_light_success == 0 ||
                    now - last_light_success >=
                        pdMS_TO_TICKS(BACKEND_LIGHT_UPLOAD_PERIOD_MS);
                if (snapshot.light_valid && light_due &&
                    now >= light_retry_not_before) {
                    Board1HttpResult result = {};
                    const esp_err_t err = Board1AgentPostLight(
                        snapshot.light_raw,
                        DoorStateText(snapshot.door_light_state),
                        DoorStateText(last_reported_light_state),
                        LIGHT_DOOR_CLOSED_MAX_RAW,
                        LIGHT_DOOR_OPEN_MIN_RAW,
                        &result);
                    if (err == ESP_OK) {
                        last_light_success = xTaskGetTickCount();
                        light_retry_not_before = 0;
                        ESP_LOGI(TAG,
                                 "B1_LIGHT raw=%u state=%s previous=%s closed_max=%u open_min=%u http=%d json_ok=1",
                                 static_cast<unsigned>(snapshot.light_raw),
                                 DoorStateText(snapshot.door_light_state),
                                 DoorStateText(last_reported_light_state),
                                 static_cast<unsigned>(LIGHT_DOOR_CLOSED_MAX_RAW),
                                 static_cast<unsigned>(LIGHT_DOOR_OPEN_MIN_RAW),
                                 result.http_status);
                        last_reported_light_state =
                            snapshot.door_light_state;
                    } else {
                        light_retry_not_before = xTaskGetTickCount() +
                            pdMS_TO_TICKS(BACKEND_LIGHT_RETRY_PERIOD_MS);
                        ESP_LOGW(TAG,
                                 "B1_LIGHT upload failed raw=%u state=%s http=%d result=%s",
                                 static_cast<unsigned>(snapshot.light_raw),
                                 DoorStateText(snapshot.door_light_state),
                                 result.http_status, esp_err_to_name(err));
                    }
                }

                const TickType_t after_light = xTaskGetTickCount();
                const bool sensor_due = last_sensor_success == 0 ||
                    after_light - last_sensor_success >=
                        pdMS_TO_TICKS(BACKEND_SENSOR_UPLOAD_PERIOD_MS);
                if (snapshot.environment_valid && sensor_due &&
                    after_light >= sensor_retry_not_before) {
                    Board1HttpResult result = {};
                    const esp_err_t err = Board1AgentPostSensor(
                        snapshot.temperature, snapshot.humidity, &result);
                    if (err == ESP_OK) {
                        last_sensor_success = xTaskGetTickCount();
                        sensor_retry_not_before = 0;
                        ESP_LOGI(TAG,
                                 "B1_SENSOR temp=%.2f hum=%.2f revision=%lu http=%d json_ok=1",
                                 snapshot.temperature, snapshot.humidity,
                                 static_cast<unsigned long>(snapshot.environment_revision),
                                 result.http_status);
                    } else {
                        sensor_retry_not_before = xTaskGetTickCount() +
                            pdMS_TO_TICKS(BACKEND_SENSOR_RETRY_PERIOD_MS);
                        ESP_LOGW(TAG,
                                 "B1_SENSOR upload failed temp=%.2f hum=%.2f revision=%lu http=%d result=%s",
                                 snapshot.temperature, snapshot.humidity,
                                 static_cast<unsigned long>(snapshot.environment_revision),
                                 result.http_status, esp_err_to_name(err));
                    }
                }
            }
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }

    struct SensorState {
        float pressure_hpa = 0.0f;
        float temperature = 0.0f;
        float humidity = 0.0f;
        uint16_t light_raw = 0;
        uint16_t smoke_raw = 0;
        uint16_t distance_mm = 0;
        uint8_t distance_status = 255;
        DoorLightState door_light_state = DoorLightState::kUnknown;
        bool pressure_valid = false;
        bool environment_valid = false;
        bool light_valid = false;
        bool smoke_valid = false;
        bool distance_valid = false;
        bool light_sampled = false;
        bool smoke_sampled = false;
        bool distance_sampled = false;
        bool pir_sampled = false;
        bool pir_motion = false;
        uint32_t environment_revision = 0;
    };

    TaskHandle_t task_ = nullptr;
    TaskHandle_t analog_task_ = nullptr;
    TaskHandle_t pir_task_ = nullptr;
    TaskHandle_t distance_task_ = nullptr;
    TaskHandle_t display_task_ = nullptr;
    TaskHandle_t asr_task_ = nullptr;
    TaskHandle_t play_task_ = nullptr;
    TaskHandle_t camera_task_ = nullptr;
    TaskHandle_t vision_upload_task_ = nullptr;
    TaskHandle_t sensor_reporter_task_ = nullptr;
    i2s_chan_handle_t mic_rx_ = nullptr;
    i2s_chan_handle_t amp_tx_ = nullptr;
    StreamBufferHandle_t play_buffer_ = nullptr;
    QueueHandle_t vision_queue_ = nullptr;
    bool mic_ready_ = false;
    bool asr_ready_ = false;
    bool speaker_ready_ = false;
    bool camera_ready_ = false;
    bool distance_ready_ = false;
    bool spl07_ready_ = false;
    bool sht_ready_ = false;
    std::atomic<bool> asr_streaming_{false};
    std::atomic<bool> vision_upload_active_{false};
    std::atomic<uint32_t> capture_requests_{0};
    TickType_t vision_retry_not_before_ = 0;
    DoorLightState door_light_state_ = DoorLightState::kUnknown;
    adc_oneshot_unit_handle_t light_adc_ = nullptr;
    adc_oneshot_unit_handle_t smoke_adc_ = nullptr;
    adc_channel_t light_adc_channel_ = ADC_CHANNEL_0;
    adc_channel_t smoke_adc_channel_ = ADC_CHANNEL_0;
    i2c_master_bus_handle_t sensor_i2c_bus_ = nullptr;
    vl53l0x_handle_t distance_sensor_ = nullptr;
    Spl07 spl07_;
    Sht30 sht_;
    StatusLcd lcd_;
    SensorState state_ = {};
    portMUX_TYPE state_mux_ = portMUX_INITIALIZER_UNLOCKED;

    static constexpr size_t kPlayBufferBytes = 16 * 1024;
};

DECLARE_BOARD(FridgeInsideBoard);
