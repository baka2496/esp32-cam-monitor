#pragma once

#include <WiFiClientSecure.h>
#include <UniversalTelegramBot.h>
#include "esp_camera.h"
#include "config.h"

// Forward declarations
struct SchedulerState;

void telegramInit(WiFiClientSecure& client);
bool sendPhotoTelegram(camera_fb_t* fb, const char* caption = nullptr);
void sendMessageTelegram(const String& message);
void sendMessageWithWebAppTelegram(const String& message, const String& buttonText, const String& webAppUrl);
// Handles at most one queued message; caller skips other heavy work that loop.
bool handleTelegramMessages(SchedulerState& state);
// false = send-only (bot shared with Hermes Agent); commands come over MCP instead.
bool telegramCommandsEnabled();
