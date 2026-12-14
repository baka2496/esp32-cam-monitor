#include "stream_server.h"
#include "stream_logic.h"
#include "camera.h"
#include <Arduino.h>
#include <WiFi.h>
#include "esp_http_server.h"
#include <lwip/sockets.h>

namespace {
httpd_handle_t server = nullptr;
constexpr int kMaxFrameFailures = 20;

// Only clients on the board's own subnet may watch, mirroring the MCP rule.
bool remoteAllowed(httpd_req_t* req) {
    const int socket = httpd_req_to_sockfd(req);
    struct sockaddr_in6 address = {};
    socklen_t length = sizeof(address);
    if (getpeername(socket, (struct sockaddr*)&address, &length) != 0) return false;
    uint32_t remote = 0;
    if (address.sin6_family == AF_INET) {
        remote = ((struct sockaddr_in*)&address)->sin_addr.s_addr;
    } else if (address.sin6_family == AF_INET6) {
        // esp_http_server listens on IPv6; IPv4 peers arrive as ::ffff:a.b.c.d.
        remote = address.sin6_addr.un.u32_addr[3];
    } else return false;
    return streamSameSubnet(remote, (uint32_t)WiFi.localIP(), (uint32_t)WiFi.subnetMask());
}

bool authorized(httpd_req_t* req) {
    char query[160];
    char key[96];
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK) return false;
    if (httpd_query_key_value(query, "key", key, sizeof(key)) != ESP_OK) return false;
    return streamTokenMatches(key);
}

esp_err_t reject(httpd_req_t* req, const char* status, const char* message) {
    httpd_resp_set_status(req, status);
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, message);
}

bool checkRequest(httpd_req_t* req) {
    if (!remoteAllowed(req)) { reject(req, "403 Forbidden", "只限同一個 WiFi 觀看"); return false; }
    if (!authorized(req)) { reject(req, "401 Unauthorized", "連結缺少或含錯誤的 key"); return false; }
    return true;
}

esp_err_t pageHandler(httpd_req_t* req) {
    if (!checkRequest(req)) return ESP_OK;
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "Referrer-Policy", "no-referrer");
    return httpd_resp_sendstr(req, streamPageHtml());
}

esp_err_t streamHandler(httpd_req_t* req) {
    if (!checkRequest(req)) return ESP_OK;
    if (!streamTryAcquire()) return reject(req, "503 Service Unavailable", "已有其他裝置正在觀看");
    streamPrepareWiFi();
    Serial.println("Live stream viewer connected");
    const int sock = httpd_req_to_sockfd(req);
    int noDelay = 1;
    setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &noDelay, sizeof(noDelay));
    char type[64];
    snprintf(type, sizeof(type), "multipart/x-mixed-replace;boundary=%s", kStreamBoundary);
    httpd_resp_set_type(req, type);
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    uint8_t* buffer = nullptr;
    size_t capacity = 0, length = 0;
    uint8_t* packet = nullptr;
    size_t packetCap = 0;
    int failures = 0;
    unsigned long sentFrames = 0;
    StreamAdapter adapter;
    adapter.reset(streamSizeLevel(cameraStreamFrameSize()), millis());
    // Time between delivered frames (grab, send, pacing and retries): what the viewer sees.
    unsigned long lastDelivered = millis();
    esp_err_t result = ESP_OK;
    while (result == ESP_OK) {
        const unsigned long started = millis();
        if (!cameraStreamFrame(buffer, capacity, length)) {
            if (++failures > kMaxFrameFailures) { Serial.println("Live stream: camera keeps failing"); break; }
            delay(100);
            continue;
        }
        const unsigned long afterGrab = millis();
        failures = 0;
        char header[128];
        const size_t headerLength = streamPartHeader(header, sizeof(header), length);
        const size_t totalLength = headerLength + length + 2;
        if (headerLength > 0 && totalLength > packetCap) {
            uint8_t* grown = (uint8_t*)ps_realloc(packet, totalLength);
            if (grown) {
                packet = grown;
                packetCap = totalLength;
            }
        }
        if (headerLength > 0 && packet && packetCap >= totalLength) {
            // Send part header, JPEG payload and CRLF in one chunk to avoid extra TCP round trips.
            memcpy(packet, header, headerLength);
            memcpy(packet + headerLength, buffer, length);
            packet[headerLength + length] = '\r';
            packet[headerLength + length + 1] = '\n';
            result = httpd_resp_send_chunk(req, (const char*)packet, totalLength);
        } else {
            result = httpd_resp_send_chunk(req, header, headerLength);
            if (result == ESP_OK) result = httpd_resp_send_chunk(req, (const char*)buffer, length);
            if (result == ESP_OK) result = httpd_resp_send_chunk(req, "\r\n", 2);
        }
        const unsigned long afterSend = millis();
        if (result == ESP_OK && (++sentFrames == 1 || sentFrames % 5 == 0)) {
            Serial.printf("Live stream #%lu: %u bytes (grab=%lums send=%lums)\n",
                          sentFrames, (unsigned)length, afterGrab - started, afterSend - afterGrab);
        }
        if (result == ESP_OK && streamAutoSize()) {
            // Follow manual switches made while watching (e.g. vga -> auto).
            const int current = streamSizeLevel(cameraStreamFrameSize());
            if (adapter.level() != current) adapter.reset(current, afterSend);
            const int before = adapter.level();
            const unsigned long periodMs = afterSend - lastDelivered;
            const float averageBefore = adapter.averageMs();
            const int level = adapter.onFrame(periodMs, afterSend);
            if (sentFrames % 50 == 0) Serial.printf("Live stream auto: level %d, avg %.0f ms/frame, bad frames dropped %lu\n", level, adapter.averageMs(), cameraStreamBadFrames());
            if (level != before) {
                cameraSetStreamFrameSize(streamLevelSize(level));
                Serial.printf("Live stream auto size: level %d -> %d (avg %.0f ms/frame)\n", before, level, averageBefore);
            }
        }
        if (result == ESP_OK) lastDelivered = afterSend;
        const unsigned long spent = afterSend - started;
        if (spent < kStreamFrameIntervalMs) delay(kStreamFrameIntervalMs - spent);
    }
    free(packet);
    free(buffer);
    streamRelease();
    streamIdleWiFi();
    Serial.println("Live stream viewer disconnected");
    return ESP_OK;
}
}  // namespace

bool streamInit() {
    if (server) return true;
    if (!streamEnabled()) {
        Serial.println("Live stream disabled: set STREAM_TOKEN (at least 16 characters)");
        return false;
    }
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = kStreamPort;
    config.ctrl_port = 32769;
    config.max_open_sockets = 3;
    config.stack_size = 8192;
    config.lru_purge_enable = true;
    if (httpd_start(&server, &config) != ESP_OK) {
        server = nullptr;
        Serial.println("Live stream server failed to start");
        return false;
    }
    httpd_uri_t page = {};
    page.uri = "/";
    page.method = HTTP_GET;
    page.handler = pageHandler;
    httpd_uri_t stream = {};
    stream.uri = "/stream";
    stream.method = HTTP_GET;
    stream.handler = streamHandler;
    httpd_register_uri_handler(server, &page);
    httpd_register_uri_handler(server, &stream);
    Serial.printf("Live stream ready: %s\n", streamBaseUrl().c_str());
    return true;
}
