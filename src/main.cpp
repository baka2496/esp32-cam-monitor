#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include "config.h"
#include "camera.h"
#include "telegram.h"
#include "scheduler.h"
#include "ai_monitor.h"
#include "mcp_server.h"
#include "device_control.h"
#include "device_identity.h"
#include "stream_logic.h"
#include "stream_server.h"

static WiFiClientSecure secureClient;
static SchedulerState schedulerState;

static void connectWiFi() {
    if (WiFi.status() == WL_CONNECTED) return;

    Serial.printf("Connecting to WiFi: %s", WIFI_SSID);
    WiFi.mode(WIFI_STA);
    streamPrepareWiFi();
    WiFi.disconnect(true);
    delay(100);
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

    int attempts = 0;
    while (WiFi.status() != WL_CONNECTED && attempts < 30) {
        delay(500);
        Serial.print(".");
        attempts++;
    }

    if (WiFi.status() == WL_CONNECTED) {
        // Re-apply after association: Arduino-ESP32 can reset modem sleep across disconnect/begin.
        streamPrepareWiFi();
        Serial.printf("\nWiFi connected! IP: %s\n", WiFi.localIP().toString().c_str());
    } else {
        Serial.println("\nWiFi connection failed, will retry...");
    }
}

static const char* kCameraMissingMessage =
    "⚠️ 監視器找不到鏡頭（鏡頭沒有回應），目前拍不到畫面。\n"
    "請把監視器電源拔掉 5 秒再插回；如果還是不行，檢查鏡頭排線有沒有鬆。";
static bool cameraMissingAlerted = false;

// One Telegram message per outage; re-armed once the camera works again.
static void checkCameraMissing() {
    if (!cameraMissing()) {
        cameraMissingAlerted = false;
        return;
    }
    if (cameraMissingAlerted || WiFi.status() != WL_CONNECTED) return;
    cameraMissingAlerted = true;
    Serial.println("Camera missing; alerting owner");
    sendMessageTelegram(kCameraMissingMessage);
}

void setup() {
    // First thing: the flash and red LEDs must never light up (covert placement).
    cameraLightsOff();
    Serial.begin(115200);
    Serial.println("\n\n=== ESP32-CAM Remote Monitor ===");

    // Initialize camera (JPEG mode)
    // A missing sensor survives soft restarts (only unplugging power helps), so keep
    // booting: Wi-Fi, MCP and Telegram stay up and the loop tells the owner.
    for (int attempt = 0; attempt < 3 && !cameraInit(); ++attempt) {
        Serial.println("Camera init failed; retrying");
        delay(2000);
    }

    if (!deviceControlInit(schedulerState)) {
        Serial.println("WARNING: Saved settings unavailable; inspect /status");
    }

    // Initialize local TFLite person detection
    if (!personDetectInit()) {
        Serial.println("WARNING: Local person detection init failed");
    }

    // Connect to WiFi
    connectWiFi();
    mcpInit();
    streamInit();
    Serial.println(deviceTag());
    Serial.println(deviceConnectionMessage());

    // Set time via NTP (needed for HTTPS certificate validation)
    configTime(8 * 3600, 0, "pool.ntp.org", "time.nist.gov");
    Serial.print("Waiting for NTP time sync");
    time_t now = time(nullptr);
    int ntpAttempts = 0;
    while (now < 8 * 3600 * 2 && ntpAttempts < 20) {
        delay(500);
        Serial.print(".");
        now = time(nullptr);
        ntpAttempts++;
    }
    Serial.println();

    // Setup secure client (skip certificate verification for simplicity)
    secureClient.setInsecure();

    // Initialize Telegram bot
    telegramInit(secureClient);

    if (cameraMissing()) {
        cameraMissingAlerted = true;
        sendMessageTelegram(kCameraMissingMessage);
    } else {
        sendMessageWithWebAppTelegram("🟢 監視器已上線", "📹 開啟即時畫面", streamRemoteViewerUrl());
    }

    Serial.println("Setup complete!");
}

void loop() {
    // Reconnect WiFi if disconnected
    if (WiFi.status() != WL_CONNECTED) {
        Serial.println("WiFi disconnected, reconnecting...");
        connectWiFi();
        if (WiFi.status() != WL_CONNECTED) {
            delay(5000);
            return;
        }
    }

    if (handleMcpClient(schedulerState)) return;

    // Handle Telegram commands
    if (handleTelegramMessages(schedulerState)) return;

    // Only one heavy camera/network job per loop (motion, then AI, then monitor).
    bool heavyJobRan = deviceMotionLoop();
    checkCameraMissing();

    // Motion alerts replace scheduled person detection: alternating JPEG motion frames
    // with grayscale inference would re-initialise the sensor every few seconds.
    if (!heavyJobRan && shouldRunAI(schedulerState) && deviceMotionEnabled()) {
        markAIRunning(schedulerState);
        markAIDone(schedulerState);
    } else if (!heavyJobRan && shouldRunAI(schedulerState)) {
        markAIRunning(schedulerState);
        heavyJobRan = true;
        Serial.println("Scheduled local person detection...");
        deviceRunScheduledAI();
        markAIDone(schedulerState);
    }

    // Periodic monitoring: capture and send photo
    if (!heavyJobRan && shouldRunMonitor(schedulerState) && streamActive()) {
        // Re-sizing the sensor for a photo would freeze the live view for seconds.
        markMonitorRunning(schedulerState);
        Serial.println("Live stream active; scheduled monitor photo skipped");
        markMonitorDone(schedulerState);
    } else if (!heavyJobRan && shouldRunMonitor(schedulerState)) {
        markMonitorRunning(schedulerState);
        Serial.println("Scheduled monitor capture...");
        String error;
        if (!deviceSendPhoto(FRAMESIZE_HD, "定期監控", error)) {
            Serial.printf("Scheduled monitor failed: %s\n", error.c_str());
            sendMessageTelegram("❌ 定期監控失敗：" + error);
        }
        markMonitorDone(schedulerState);
    }

    delay(10);
}
