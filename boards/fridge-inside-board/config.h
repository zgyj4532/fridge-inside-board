#pragma once

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/i2s_std.h"
#include "driver/spi_master.h"

// Analog light sensor wiring:
//   VCC -> 3V3
//   GND -> GND
//   AO  -> GPIO14 (ESP32-S3 ADC1)
// GPIO14 must never receive more than 3.3 V.
#define LIGHT_SENSOR_PIN         GPIO_NUM_14
#define LIGHT_SAMPLE_PERIOD_MS   1000
// Fridge-door hysteresis for the physical installation: darkness means the
// door is closed, while bright light means it is open. The gap between the
// thresholds retains the previous state and prevents duplicate photographs.
#define LIGHT_DOOR_CLOSED_MAX_RAW 2000
#define LIGHT_DOOR_OPEN_MIN_RAW   3000

// Smoke/gas sensor module wiring (AO must stay at or below 3.3 V):
//   GND -> GND
//   AO  -> GPIO1 (ESP32-S3 ADC1)
// The module's DO pin is intentionally left disconnected.
#define SMOKE_SENSOR_AO_PIN       GPIO_NUM_1

// PIR motion sensor wiring:
//   VCC -> 3V3
//   GND -> GND
//   OUT -> GPIO46 (HIGH while motion is detected)
#define PIR_SENSOR_PIN             GPIO_NUM_46
#define PIR_SENSOR_ACTIVE_LEVEL    1
#define PIR_SAMPLE_PERIOD_MS       100

// GC2145 SCCB, VL53L0X, SPL07 and SHT30 share I2C1 on the camera's fixed
// GPIO4/GPIO5 bus. Their 7-bit addresses do not conflict.
#define SENSOR_I2C_PORT             I2C_NUM_1
#define SENSOR_I2C_SDA              GPIO_NUM_4
#define SENSOR_I2C_SCL              GPIO_NUM_5
#define SPL07_ADDR_DEFAULT           0x77
#define SPL07_ADDR_ALTERNATE         0x76
#define SHT30_ADDR                   0x44
#define ENV_SENSOR_SAMPLE_PERIOD_MS  1000
#define VL53L0X_SAMPLE_PERIOD_MS     250

// Local FastAPI reporting is independent from sensor sampling and BLE.
#define BACKEND_SENSOR_UPLOAD_PERIOD_MS 10000
#define BACKEND_SENSOR_RETRY_PERIOD_MS   2000
// Keep local threshold sampling at 1 Hz, but avoid creating one TCP connection
// per second. Door-state transitions bypass this cadence in the reporter.
#define BACKEND_LIGHT_UPLOAD_PERIOD_MS   2000
#define BACKEND_LIGHT_RETRY_PERIOD_MS    5000
#define BACKEND_VISION_RETRY_BASE_MS     1000
// A timed-out response does not prove the backend skipped reconciliation.
// Send each JPEG once; the next door/schedule event is safer than duplicating
// inventory changes for an ambiguously completed request.
#define BACKEND_VISION_RETRY_ATTEMPTS    1

// Door-cycle feedback played through the already-connected I2S amplifier.
#define CAPTURE_BEEP_FREQUENCY_HZ 1000
#define CAPTURE_BEEP_DURATION_MS  120
#define CAPTURE_BEEP_AMPLITUDE    6000

// On-board OpenJumper ESP32 AIOT BASIC ST7789 SPI LCD. The board package
// routes the dedicated LCD bus to SCK=21 and MOSI=47; CS/DC are 44/43.
// These are not the generic ESP32-S3 SPI pins used by the SD-card bus.
#define DISPLAY_SPI_HOST           SPI2_HOST
#define DISPLAY_PIN_SCK            GPIO_NUM_21
#define DISPLAY_PIN_MOSI           GPIO_NUM_47
#define DISPLAY_PIN_CS             GPIO_NUM_44
#define DISPLAY_PIN_DC             GPIO_NUM_43
#define DISPLAY_PIN_RST            GPIO_NUM_NC
#define DISPLAY_WIDTH              240
#define DISPLAY_HEIGHT             320
#define DISPLAY_SPI_CLK_HZ         (40 * 1000 * 1000)
#define DISPLAY_REFRESH_PERIOD_MS  1000

// The microphone and amplifier are two independent raw-I2S modules. They do
// not contain an ES8311 and must not be routed through Es8311Codec.
// Agent Link live ASR/TTS uses PCM16 mono at 16 kHz.
// Microphone (RX): I2S0, BCLK=41, WS=42, DIN=2.
// Amplifier (TX):  I2S1, BCLK=39, WS=40, DOUT=38.
#define AUDIO_SAMPLE_RATE             16000
#define AUDIO_MIC_I2S_PORT            I2S_NUM_0
#define AUDIO_MIC_PIN_BCLK            GPIO_NUM_41
#define AUDIO_MIC_PIN_WS              GPIO_NUM_42
#define AUDIO_MIC_PIN_DATA            GPIO_NUM_2
#define AUDIO_AMP_I2S_PORT            I2S_NUM_1
#define AUDIO_AMP_PIN_BCLK            GPIO_NUM_39
#define AUDIO_AMP_PIN_WS              GPIO_NUM_40
#define AUDIO_AMP_PIN_DATA            GPIO_NUM_38

// Use the board's BOOT key for ASR. It idles HIGH and is pulled LOW while
// pressed. Do not hold it during reset.
#define AUDIO_ASR_BUTTON_PIN          GPIO_NUM_0
#define AUDIO_ASR_BUTTON_ACTIVE_LEVEL 0

// GC2145 DVP camera wiring is fixed and cannot be moved.
#define CAM_PIN_PWDN            -1
#define CAM_PIN_RESET           -1
#define CAM_PIN_XCLK            GPIO_NUM_15
#define CAM_PIN_SIOD            GPIO_NUM_4
#define CAM_PIN_SIOC            GPIO_NUM_5
#define CAM_PIN_D7              GPIO_NUM_16
#define CAM_PIN_D6              GPIO_NUM_17
#define CAM_PIN_D5              GPIO_NUM_18
#define CAM_PIN_D4              GPIO_NUM_12
#define CAM_PIN_D3              GPIO_NUM_10
#define CAM_PIN_D2              GPIO_NUM_8
#define CAM_PIN_D1              GPIO_NUM_9
#define CAM_PIN_D0              GPIO_NUM_11
#define CAM_PIN_VSYNC           GPIO_NUM_6
#define CAM_PIN_HREF            GPIO_NUM_7
#define CAM_PIN_PCLK            GPIO_NUM_13
#define CAM_XCLK_FREQ_HZ        (20 * 1000 * 1000)

// External snapshot button: GPIO3 to GND, internal pull-up, active LOW.
#define CAPTURE_BUTTON_PIN          GPIO_NUM_3
#define CAPTURE_BUTTON_ACTIVE_LEVEL 0

#define CAMERA_MASK_TOP_ROWS       8
#define CAMERA_RGB565_BYTE_SWAP    0
#define CAMERA_PREVIEW_PERIOD_MS   100
#define CAMERA_PERIODIC_CAPTURE_MS (60 * 1000)
