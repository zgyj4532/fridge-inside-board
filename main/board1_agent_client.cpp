#include "board1_agent_client.h"

#include <algorithm>
#include <atomic>
#include <climits>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>

#include "cJSON.h"
#include "dev_secrets.h"
#include "esp_http_client.h"
#include "esp_random.h"

namespace {

constexpr const char* kDeviceId = "fridge_002";
constexpr const char* kNodeId = "collector";
constexpr const char* kFirmwareVersion = "fridge-inside-board/1.0.0";
constexpr size_t kMaxVisionBytes = 2U * 1024U * 1024U;
constexpr int kHealthTimeoutMs = 5000;
constexpr int kSensorTimeoutMs = 8000;
constexpr int kLightTimeoutMs = 5000;
// The outside-board's proven camera path allows the backend enough time to
// receive the JPEG and run synchronous vision work. Keep this longer than the
// small sensor timeouts so one slow image does not trigger duplicate retries.
constexpr int kVisionTimeoutMs = 45000;
constexpr int kAudioTimeoutMs = 30000;

struct ResponseBuffer {
    char bytes[2048] = {};
    size_t used = 0;
    bool truncated = false;
};

struct AudioStreamContext {
    Board1AudioChunkSink sink = nullptr;
    void* sink_context = nullptr;
    size_t received = 0;
    esp_err_t sink_result = ESP_OK;
};

std::mutex s_http_mutex;
std::once_flag s_boot_id_once;
std::atomic<uint32_t> s_request_sequence{0};
std::atomic<bool> s_vision_upload_active{false};
uint32_t s_boot_id = 0;

esp_err_t OnHttpEvent(esp_http_client_event_t* event) {
    if (!event || event->event_id != HTTP_EVENT_ON_DATA || !event->data ||
        event->data_len <= 0) {
        return ESP_OK;
    }
    auto* response = static_cast<ResponseBuffer*>(event->user_data);
    if (!response) return ESP_OK;

    const size_t incoming = static_cast<size_t>(event->data_len);
    const size_t available = sizeof(response->bytes) - 1U - response->used;
    const size_t copied = std::min(incoming, available);
    if (copied > 0) {
        memcpy(response->bytes + response->used, event->data, copied);
        response->used += copied;
        response->bytes[response->used] = '\0';
    }
    if (copied != incoming) response->truncated = true;
    return ESP_OK;
}

esp_err_t OnAudioHttpEvent(esp_http_client_event_t* event) {
    if (!event || event->event_id != HTTP_EVENT_ON_DATA || !event->data ||
        event->data_len <= 0) {
        return ESP_OK;
    }
    auto* stream = static_cast<AudioStreamContext*>(event->user_data);
    if (!stream || !stream->sink) return ESP_ERR_INVALID_STATE;
    if (stream->sink_result != ESP_OK) return stream->sink_result;
    // Never forward an HTTP error body to the amplifier as if it were PCM.
    if (esp_http_client_get_status_code(event->client) != 200) return ESP_OK;

    const size_t bytes = static_cast<size_t>(event->data_len);
    stream->sink_result = stream->sink(
        static_cast<const uint8_t*>(event->data), bytes,
        stream->sink_context);
    if (stream->sink_result == ESP_OK) stream->received += bytes;
    return stream->sink_result;
}

bool IsHttpSuccess(int status) { return status >= 200 && status < 300; }

bool IsDoorState(const char* state) {
    return state && (strcmp(state, "WAIT") == 0 ||
                     strcmp(state, "OPEN") == 0 ||
                     strcmp(state, "CLOSED") == 0);
}

esp_err_t SetCommonHeaders(esp_http_client_handle_t client,
                           const char* request_id) {
    // keep_alive_enable configures TCP keepalive probes; it does not disable
    // HTTP/1.1 persistence. Asking the server to close each response prevents
    // timed-out ESP requests from accumulating as stale Uvicorn connections.
    esp_err_t err = esp_http_client_set_header(client, "Connection", "close");
    if (err == ESP_OK) {
        err = esp_http_client_set_header(client, "X-Device-ID", kDeviceId);
    }
    if (err == ESP_OK) {
        err = esp_http_client_set_header(client, "X-Node-ID", kNodeId);
    }
    if (err == ESP_OK) {
        err = esp_http_client_set_header(client, "X-Firmware-Version",
                                         kFirmwareVersion);
    }
    if (err == ESP_OK && request_id && request_id[0] != '\0') {
        err = esp_http_client_set_header(client, "X-Request-ID", request_id);
    }
    if (err == ESP_OK && BOARD1_DEV_NODE_TOKEN[0] != '\0') {
        char authorization[192] = {};
        const int written = snprintf(authorization, sizeof(authorization),
                                     "Bearer %s", BOARD1_DEV_NODE_TOKEN);
        if (written <= 0 || static_cast<size_t>(written) >= sizeof(authorization)) {
            return ESP_ERR_INVALID_SIZE;
        }
        err = esp_http_client_set_header(client, "Authorization", authorization);
    }
    return err;
}

esp_err_t Perform(const char* path, esp_http_client_method_t method,
                  const char* content_type, const char* request_id,
                  const uint8_t* body, size_t body_bytes, int timeout_ms,
                  ResponseBuffer* response, int* http_status) {
    if (!path || !response || !http_status || BOARD1_DEV_AGENT_HOST[0] == '\0') {
        return ESP_ERR_INVALID_ARG;
    }
    if (body_bytes > INT_MAX) return ESP_ERR_INVALID_SIZE;

    char url[192] = {};
    const int url_length = snprintf(url, sizeof(url), "http://%s:%d%s",
                                    BOARD1_DEV_AGENT_HOST,
                                    BOARD1_DEV_AGENT_PORT, path);
    if (url_length <= 0 || static_cast<size_t>(url_length) >= sizeof(url)) {
        return ESP_ERR_INVALID_SIZE;
    }

    std::lock_guard<std::mutex> lock(s_http_mutex);
    esp_http_client_config_t config = {};
    config.url = url;
    config.method = method;
    config.timeout_ms = timeout_ms;
    config.keep_alive_enable = false;
    config.event_handler = OnHttpEvent;
    config.user_data = response;
    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (!client) return ESP_ERR_NO_MEM;

    esp_err_t err = SetCommonHeaders(client, request_id);
    if (method == HTTP_METHOD_POST) {
        if (!content_type || !body || body_bytes == 0) {
            esp_http_client_cleanup(client);
            return ESP_ERR_INVALID_ARG;
        }
        if (err == ESP_OK) {
            err = esp_http_client_set_header(client, "Content-Type", content_type);
        }
        if (err == ESP_OK) {
            err = esp_http_client_set_post_field(
                client, reinterpret_cast<const char*>(body),
                static_cast<int>(body_bytes));
        }
    }
    if (err == ESP_OK) err = esp_http_client_perform(client);
    *http_status = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);
    return err;
}

esp_err_t PerformAudioGet(const char* path, Board1AudioChunkSink sink,
                          void* sink_context, Board1HttpResult* result) {
    if (!path || !sink || !result || BOARD1_DEV_AGENT_HOST[0] == '\0') {
        return ESP_ERR_INVALID_ARG;
    }

    char url[192] = {};
    const int url_length = snprintf(url, sizeof(url), "http://%s:%d%s",
                                    BOARD1_DEV_AGENT_HOST,
                                    BOARD1_DEV_AGENT_PORT, path);
    if (url_length <= 0 || static_cast<size_t>(url_length) >= sizeof(url)) {
        return ESP_ERR_INVALID_SIZE;
    }

    std::lock_guard<std::mutex> lock(s_http_mutex);
    AudioStreamContext stream = {
        .sink = sink,
        .sink_context = sink_context,
    };
    esp_http_client_config_t config = {};
    config.url = url;
    config.method = HTTP_METHOD_GET;
    config.timeout_ms = kAudioTimeoutMs;
    config.keep_alive_enable = false;
    config.event_handler = OnAudioHttpEvent;
    config.user_data = &stream;
    esp_http_client_handle_t client = esp_http_client_init(&config);
    if (!client) return ESP_ERR_NO_MEM;

    esp_err_t err = SetCommonHeaders(client, nullptr);
    if (err == ESP_OK) err = esp_http_client_perform(client);
    result->http_status = esp_http_client_get_status_code(client);
    result->response_bytes = stream.received;
    result->response_ok = err == ESP_OK && stream.sink_result == ESP_OK &&
                          result->http_status == 200 && stream.received > 0;
    esp_http_client_cleanup(client);

    if (stream.sink_result != ESP_OK) return stream.sink_result;
    if (err != ESP_OK) return err;
    return result->response_ok ? ESP_OK : ESP_FAIL;
}

esp_err_t ParseOkResponse(const ResponseBuffer& response,
                          Board1HttpResult* result) {
    cJSON* root = cJSON_Parse(response.bytes);
    result->response_json = cJSON_IsObject(root);
    if (result->response_json) {
        const cJSON* ok = cJSON_GetObjectItemCaseSensitive(root, "ok");
        result->response_ok = cJSON_IsTrue(ok);
    }
    cJSON_Delete(root);
    return result->response_json && result->response_ok
               ? ESP_OK
               : ESP_ERR_INVALID_RESPONSE;
}

esp_err_t FinishPost(esp_err_t perform_result,
                     const ResponseBuffer& response,
                     Board1HttpResult* result) {
    result->response_bytes = response.used;
    result->response_truncated = response.truncated;
    if (perform_result != ESP_OK) return perform_result;
    if (!IsHttpSuccess(result->http_status) || response.truncated) {
        return ESP_FAIL;
    }
    return ParseOkResponse(response, result);
}

}  // namespace

void Board1AgentMakeRequestId(char* out, size_t out_size) {
    if (!out || out_size == 0) return;
    std::call_once(s_boot_id_once, [] {
        s_boot_id = esp_random();
        if (s_boot_id == 0) s_boot_id = 1;
    });
    const uint32_t sequence =
        s_request_sequence.fetch_add(1, std::memory_order_relaxed) + 1U;
    snprintf(out, out_size, "collector-%08lx-%08lx",
             static_cast<unsigned long>(s_boot_id),
             static_cast<unsigned long>(sequence));
    out[out_size - 1U] = '\0';
}

void Board1AgentSetVisionUploadActive(bool active) {
    s_vision_upload_active.store(active, std::memory_order_release);
}

bool Board1AgentVisionUploadActive() {
    return s_vision_upload_active.load(std::memory_order_acquire);
}

esp_err_t Board1AgentHealthCheck(Board1HttpResult* result) {
    if (!result) return ESP_ERR_INVALID_ARG;
    *result = {};
    auto* response = static_cast<ResponseBuffer*>(calloc(1, sizeof(ResponseBuffer)));
    if (!response) return ESP_ERR_NO_MEM;
    const esp_err_t err = Perform("/health", HTTP_METHOD_GET, nullptr, nullptr,
                                  nullptr, 0, kHealthTimeoutMs, response,
                                  &result->http_status);
    result->response_bytes = response->used;
    result->response_truncated = response->truncated;
    free(response);
    if (err != ESP_OK) return err;
    return result->http_status == 200 ? ESP_OK : ESP_FAIL;
}

esp_err_t Board1AgentPostSensor(float temperature, float humidity,
                                Board1HttpResult* result) {
    if (!result || !std::isfinite(temperature) || !std::isfinite(humidity) ||
        temperature < -40.0f || temperature > 125.0f || humidity < 0.0f ||
        humidity > 100.0f) {
        return ESP_ERR_INVALID_ARG;
    }
    *result = {};
    char body[160] = {};
    const int body_length = snprintf(
        body, sizeof(body),
        "{\"temperature\":%.2f,\"humidity\":%.2f,\"device_id\":\"%s\"}",
        temperature, humidity, kDeviceId);
    if (body_length <= 0 || static_cast<size_t>(body_length) >= sizeof(body)) {
        return ESP_ERR_INVALID_SIZE;
    }
    char request_id[64] = {};
    Board1AgentMakeRequestId(request_id, sizeof(request_id));
    auto* response = static_cast<ResponseBuffer*>(calloc(1, sizeof(ResponseBuffer)));
    if (!response) return ESP_ERR_NO_MEM;
    const esp_err_t err = Perform(
        "/api/sensor", HTTP_METHOD_POST, "application/json", request_id,
        reinterpret_cast<const uint8_t*>(body),
        static_cast<size_t>(body_length), kSensorTimeoutMs, response,
        &result->http_status);
    const esp_err_t final_result = FinishPost(err, *response, result);
    free(response);
    return final_result;
}

esp_err_t Board1AgentPostLight(uint16_t raw, const char* door_state,
                               const char* previous_state,
                               uint16_t closed_max_raw,
                               uint16_t open_min_raw,
                               Board1HttpResult* result) {
    if (!result || raw > 4095U || !IsDoorState(door_state) ||
        !IsDoorState(previous_state) || closed_max_raw >= open_min_raw ||
        open_min_raw > 4095U) {
        return ESP_ERR_INVALID_ARG;
    }

    *result = {};
    char body[256] = {};
    const int body_length = snprintf(
        body, sizeof(body),
        "{\"raw\":%u,\"door_state\":\"%s\",\"previous_state\":\"%s\","
        "\"closed_max_raw\":%u,\"open_min_raw\":%u,\"device_id\":\"%s\"}",
        static_cast<unsigned>(raw), door_state, previous_state,
        static_cast<unsigned>(closed_max_raw),
        static_cast<unsigned>(open_min_raw), kDeviceId);
    if (body_length <= 0 || static_cast<size_t>(body_length) >= sizeof(body)) {
        return ESP_ERR_INVALID_SIZE;
    }

    char request_id[64] = {};
    Board1AgentMakeRequestId(request_id, sizeof(request_id));
    auto* response = static_cast<ResponseBuffer*>(calloc(1, sizeof(ResponseBuffer)));
    if (!response) return ESP_ERR_NO_MEM;
    const esp_err_t err = Perform(
        "/api/light", HTTP_METHOD_POST, "application/json", request_id,
        reinterpret_cast<const uint8_t*>(body),
        static_cast<size_t>(body_length), kLightTimeoutMs, response,
        &result->http_status);
    const esp_err_t final_result = FinishPost(err, *response, result);
    free(response);
    return final_result;
}

esp_err_t Board1AgentPostVision(const char* trigger, const char* request_id,
                                const uint8_t* jpeg, size_t jpeg_bytes,
                                Board1HttpResult* result) {
    if (!trigger || !request_id || request_id[0] == '\0' || !jpeg ||
        jpeg_bytes < 4U || jpeg_bytes > kMaxVisionBytes || !result) {
        return ESP_ERR_INVALID_ARG;
    }
    if (strcmp(trigger, "schedule") != 0 && strcmp(trigger, "door") != 0) {
        return ESP_ERR_INVALID_ARG;
    }
    if (jpeg[0] != 0xFFU || jpeg[1] != 0xD8U ||
        jpeg[jpeg_bytes - 2U] != 0xFFU || jpeg[jpeg_bytes - 1U] != 0xD9U) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    *result = {};
    char path[64] = {};
    snprintf(path, sizeof(path), "/api/vision?trigger=%s", trigger);
    auto* response = static_cast<ResponseBuffer*>(calloc(1, sizeof(ResponseBuffer)));
    if (!response) return ESP_ERR_NO_MEM;
    const esp_err_t err = Perform(path, HTTP_METHOD_POST, "image/jpeg",
                                  request_id, jpeg, jpeg_bytes,
                                  kVisionTimeoutMs, response,
                                  &result->http_status);
    const esp_err_t final_result = FinishPost(err, *response, result);
    free(response);
    return final_result;
}

esp_err_t Board1AgentStreamCaptureComplete(Board1AudioChunkSink sink,
                                            void* context,
                                            Board1HttpResult* result) {
    if (!result) return ESP_ERR_INVALID_ARG;
    *result = {};
    return PerformAudioGet("/api/audio/capture-complete", sink, context,
                           result);
}
