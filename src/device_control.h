#pragma once

#include <ArduinoJson.h>
#include "camera.h"
#include "scheduler.h"

// One control path for Telegram, MCP and scheduled work.
bool deviceControlInit(SchedulerState& state);
bool deviceConfigure(const char* group, JsonObjectConst args, SchedulerState& state, String& error);
void deviceStatus(JsonObject data, const SchedulerState& state);
void deviceDetectionStatus(JsonObject data);
bool deviceDetect(String& error);
camera_fb_t* deviceCapture(framesize_t resolution);
bool deviceSendPhoto(framesize_t resolution, const char* caption, String& error);
void deviceRecordTelegram(bool success);
void deviceRecordMcpPhoto(bool success);
bool deviceResolution(const char* name, framesize_t& resolution);
bool deviceActionReady(String& error);
void deviceActionDone();
void deviceRunScheduledAI();
// Motion alerts. Loop: samples ~1/s when no one is watching, sends any photo the
// stream task queued; returns true when it did camera/network work this loop.
bool deviceMotionLoop();
// Live-stream task: feed each sent frame (rate-limited inside); never blocks on Telegram.
void deviceMotionStreamFrame(const uint8_t* jpeg, size_t length);
bool deviceMotionEnabled();
