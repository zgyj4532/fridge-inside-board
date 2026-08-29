#pragma once

#include <cstddef>
#include <cstdint>

#include "esp_err.h"

struct Board1HttpResult {
    int http_status = 0;
    bool response_json = false;
    bool response_ok = false;
    bool response_truncated = false;
    size_t response_bytes = 0;
};

using Board1AudioChunkSink =
    esp_err_t (*)(const uint8_t* pcm16, size_t bytes, void* context);

// GET /health. Success requires HTTP 200.
esp_err_t Board1AgentHealthCheck(Board1HttpResult* result);

// POST the latest valid SHT30 sample to /api/sensor. Success requires a 2xx
// response whose JSON body contains ok=true.
esp_err_t Board1AgentPostSensor(float temperature, float humidity,
                                Board1HttpResult* result);

// POST one real-time photoresistor sample to /api/light. The threshold values
// are included so backend logs are sufficient for field calibration.
esp_err_t Board1AgentPostLight(uint16_t raw, const char* door_state,
                               const char* previous_state,
                               uint16_t closed_max_raw,
                               uint16_t open_min_raw,
                               Board1HttpResult* result);

// POST one raw JPEG to /api/vision?trigger=schedule|door. request_id must be
// reused by the caller for retries of the same image.
esp_err_t Board1AgentPostVision(const char* trigger, const char* request_id,
                                const uint8_t* jpeg, size_t jpeg_bytes,
                                Board1HttpResult* result);

// GET the fixed "拍摄完成" PCM16/16 kHz prompt and stream it to the caller.
esp_err_t Board1AgentStreamCaptureComplete(Board1AudioChunkSink sink,
                                            void* context,
                                            Board1HttpResult* result);

// Creates a boot-scoped request ID suitable for X-Request-ID.
void Board1AgentMakeRequestId(char* out, size_t out_size);

// Gives the camera upload priority over health and telemetry requests. The
// flag is set before waiting for the shared HTTP slot, so lower-bandwidth
// requests cannot continuously jump ahead of a queued JPEG.
void Board1AgentSetVisionUploadActive(bool active);
bool Board1AgentVisionUploadActive();
