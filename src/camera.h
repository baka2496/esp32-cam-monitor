#pragma once

#include "esp_camera.h"
#include <stdint.h>

// AI Thinker ESP32-CAM pin definitions
#define PWDN_GPIO_NUM  32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM   0
#define SIOD_GPIO_NUM  26
#define SIOC_GPIO_NUM  27
#define Y9_GPIO_NUM    35
#define Y8_GPIO_NUM    34
#define Y7_GPIO_NUM    39
#define Y6_GPIO_NUM    36
#define Y5_GPIO_NUM    21
#define Y4_GPIO_NUM    19
#define Y3_GPIO_NUM    18
#define Y2_GPIO_NUM     5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM  23
#define PCLK_GPIO_NUM  22

// On-board lights: white flash LED (active high) and red status LED (active low).
#define FLASH_LED_GPIO 4
#define RED_LED_GPIO  33

// Drive both on-board LEDs off. Call first in setup(): a floating flash pin can glow.
void cameraLightsOff();

// Default: JPEG mode for Telegram photos.
bool cameraInit();
// Power down the OV2640 sensor & stop XCLK to cut heat and 2.4GHz RF interference while idle.
void cameraSleep();
// Power down if idle for at least idleMs; returns true when transitioned to sleep.
bool cameraCheckIdle(unsigned long idleMs = 10000);
bool cameraIsAwake();

constexpr int kMaxManualExposure = 1200;  // OV2640 AEC lines; one full frame at UXGA.
// Live view: VGA (640x480) + quality 12 for smooth high-FPS streaming while staying clear on phones.
constexpr framesize_t kStreamFrameSize = FRAMESIZE_VGA;
constexpr int kStreamJpegQuality = 12;
// Live-view size can be switched at runtime (saved separately from the settings blob):
// "vga" 640x480 clearest (default), "hvga" 480x320 ~40% smaller frames, "qvga" 320x240
// ~60% smaller frames. On a weak Wi-Fi link smaller frames mean more frames per second.
framesize_t cameraStreamFrameSize();
void cameraSetStreamFrameSize(framesize_t size);

struct CameraSettings {
    int brightness = 0;
    int contrast = 0;
    int saturation = 0;
    int exposureLevel = 1;
    int gainCeiling = GAINCEILING_16X;
    int jpegQuality = 8;
    int manualExposure = 0;  // 0 = automatic exposure; 1..1200 = fixed exposure lines.
};

CameraSettings cameraSettings();
// Clockwise degrees (0/90/180/270) that turn the mounted camera's picture upright. Applies to
// photos and to the person model's input; the raw live stream is rotated by the viewer side.
int cameraRotation();
bool cameraSetRotation(int degreesCw);
// Give back a frame from capturePhoto(), which may be a rotated copy instead of a driver buffer.
void cameraPhotoReturn(camera_fb_t* frame);
// Gain and white balance stay automatic; exposure is automatic unless manualExposure > 0.
bool cameraSetSettings(const CameraSettings& settings);

// Copy one live JPEG frame (VGA, CIF without PSRAM) into a caller-owned growable buffer.
// Safe to call from the stream task: every camera entry point shares one recursive lock.
bool cameraStreamFrame(uint8_t*& buffer, size_t& capacity, size_t& length);
// True when the buffer starts with a JPEG start marker and ends with an end marker
// (allowing a little zero padding). Truncated or garbled frames fail this check.
bool cameraJpegLooksComplete(const uint8_t* data, size_t length);
// Live frames dropped because they failed cameraJpegLooksComplete, since boot.
unsigned long cameraStreamBadFrames();

// Capture JPEG at the requested frame size (camera must be in JPEG mode).
camera_fb_t* capturePhoto(framesize_t frameSize);

// Capture one 96x96 grayscale frame into outBuf (must be kMaxImageSize bytes).
// Switches to grayscale only if needed; leaves gray mode until JPEG capture needs it
// (lazy restore) to avoid per-frame deinit/init thrashing.
// Returns true on success.
bool captureGray96(uint8_t* outBuf, size_t outBufLen);
