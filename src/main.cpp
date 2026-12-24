#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <esp_task_wdt.h>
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
static unsigned long lastOnline = 0;
// Nobody can reach a board that is stuck or off Wi-Fi, so it has to restart by itself.
static constexpr unsigned long kOfflineRestartMs = 5UL * 60 * 1000;
static constexpr uint32_t kStuckRestartSec = 300;  // longer than the slowest alert with retries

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
        // Stay cool in modem-sleep when idle; full-speed Wi-Fi turns on only while streaming.
        if (streamActive()) streamPrepareWiFi();
        else streamIdleWiFi();
        Serial.printf("\nWiFi connected! IP: %s\n", WiFi.localIP().toString().c_str());
    } else {
        Serial.println("\nWiFi connection failed, will retry...");
    }
}

void setup() {
    // First thing: the flash and red LEDs must never light up (covert placement).
    cameraLightsOff();
    btStop();  // Bluetooth is unused; keep its radio off to reduce heat and RF noise.
    Serial.begin(115200);
    Serial.println("\n\n=== ESP32-CAM Remote Monitor ===");

    // Initialize camera (JPEG mode)
    if (!cameraInit()) {
        // cameraInit() left the sensor unpowered; 10 s off is what revived a hung one on the bench.
        Serial.println("FATAL: Camera init failed, restarting in 10 s...");
        delay(10000);
        ESP.restart();
    }

    if (!deviceControlInit(schedulerState)) {
        Serial.println("WARNING: Saved settings unavailable; inspect /status");
    }

    // Skip boot-time TFLite person detection init unless explicitly enabled (saves ~100 KB RAM & boot heat).
    if (schedulerState.aiEnabled && !personDetectInit()) {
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

    sendMessageWithWebAppTelegram("🟢 監視器已上線", "📹 開啟即時畫面", streamRemoteViewerUrl());

    lastOnline = millis();
    esp_task_wdt_init(kStuckRestartSec, true);
    enableLoopWDT();
    Serial.println("Setup complete!");
}

void loop() {
    // Reconnect WiFi if disconnected
    if (WiFi.status() != WL_CONNECTED) {
        Serial.println("WiFi disconnected, reconnecting...");
        connectWiFi();
        if (WiFi.status() != WL_CONNECTED) {
            if (millis() - lastOnline > kOfflineRestartMs) {
                Serial.println("WiFi unavailable for 5 minutes, restarting...");
                ESP.restart();
            }
            delay(5000);
            return;
        }
    }
    lastOnline = millis();

    if (handleMcpClient(schedulerState)) return;

    // Handle Telegram commands
    if (handleTelegramMessages(schedulerState)) return;

    // Only one heavy camera/network job per loop (AI preferred when both due).
    bool heavyJobRan = false;

    // Local person detection: gray inference, then JPEG alert if person found
    if (shouldRunAI(schedulerState)) {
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

    // Power down the OV2640 sensor + XCLK when nobody has watched or taken a photo for 10s.
    if (!streamActive()) {
        cameraCheckIdle(10000);
    }

    delay(10);
}
