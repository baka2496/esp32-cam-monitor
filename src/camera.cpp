#include "camera.h"
#include "gray_image.h"
#include "model_settings.h"
#include <Arduino.h>
#include <string.h>
#include "esp_jpg_decode.h"
#include "img_converters.h"
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

static SemaphoreHandle_t g_cameraMutex = nullptr;

// The live-stream task and the main loop both use the sensor; one recursive lock
// serialises format switches, register writes and frame grabs.
class CameraLock {
public:
    CameraLock() {
        if (!g_cameraMutex) g_cameraMutex = xSemaphoreCreateRecursiveMutex();
        xSemaphoreTakeRecursive(g_cameraMutex, portMAX_DELAY);
    }
    ~CameraLock() { xSemaphoreGiveRecursive(g_cameraMutex); }
    CameraLock(const CameraLock&) = delete;
    CameraLock& operator=(const CameraLock&) = delete;
};

void cameraLightsOff() {
    pinMode(FLASH_LED_GPIO, OUTPUT);
    digitalWrite(FLASH_LED_GPIO, LOW);
    pinMode(RED_LED_GPIO, OUTPUT);
    digitalWrite(RED_LED_GPIO, HIGH);
    if (!g_cameraMutex) g_cameraMutex = xSemaphoreCreateRecursiveMutex();
}

static bool g_cameraReady = false;
static unsigned long g_lastCameraUseMs = 0;
static pixformat_t g_currentFormat = PIXFORMAT_JPEG;
static int g_initFailStreak = 0;
static CameraSettings g_settings;
static bool g_settingsChanged = true;
static int g_rotationCw = 0;
static int g_activeQuality = -1;  // JPEG quality last written to the sensor
static int g_lastJpegLevels[3] = {};
static bool g_haveJpegLevels = false;

static bool applyCameraSettings(const CameraSettings& settings) {
    sensor_t* sensor = esp_camera_sensor_get();
    if (!sensor) return false;
    int err = 0;
    err |= sensor->set_brightness(sensor, settings.brightness);
    err |= sensor->set_contrast(sensor, settings.contrast);
    err |= sensor->set_saturation(sensor, settings.saturation);
    err |= sensor->set_ae_level(sensor, settings.exposureLevel);
    err |= sensor->set_gainceiling(sensor, (gainceiling_t)settings.gainCeiling);
    err |= sensor->set_quality(sensor, settings.jpegQuality);
    g_activeQuality = settings.jpegQuality;
    err |= sensor->set_aec2(sensor, 1);
    const bool autoExposure = settings.manualExposure == 0;
    err |= sensor->set_exposure_ctrl(sensor, autoExposure ? 1 : 0);
    if (!autoExposure) err |= sensor->set_aec_value(sensor, settings.manualExposure);
    err |= sensor->set_gain_ctrl(sensor, 1);
    err |= sensor->set_whitebal(sensor, 1);
    err |= sensor->set_awb_gain(sensor, 1);
    err |= sensor->set_wb_mode(sensor, 0);
    err |= sensor->set_bpc(sensor, 1);
    err |= sensor->set_wpc(sensor, 1);
    err |= sensor->set_raw_gma(sensor, 1);
    err |= sensor->set_lenc(sensor, 1);
    if (err) Serial.println("Failed to apply camera settings");
    return err == 0;
}

CameraSettings cameraSettings() { return g_settings; }

bool cameraSetSettings(const CameraSettings& settings) {
    if (settings.brightness < -2 || settings.brightness > 2 ||
        settings.contrast < -2 || settings.contrast > 2 ||
        settings.saturation < -2 || settings.saturation > 2 ||
        settings.exposureLevel < -2 || settings.exposureLevel > 2 ||
        settings.gainCeiling < GAINCEILING_2X || settings.gainCeiling > GAINCEILING_128X ||
        settings.jpegQuality < 8 || settings.jpegQuality > 20 ||
        settings.manualExposure < 0 || settings.manualExposure > kMaxManualExposure) return false;
    CameraLock lock;
    if (g_cameraReady && !applyCameraSettings(settings)) {
        // A partial register write must not leave an unknown active configuration.
        esp_camera_deinit();
        g_cameraReady = false;
        return false;
    }
    g_settings = settings;
    g_settingsChanged = true;
    return true;
}

static constexpr unsigned long kSensorRestMs = 3000;

static void sensorPowerOff() {
    pinMode(PWDN_GPIO_NUM, OUTPUT);
    digitalWrite(PWDN_GPIO_NUM, HIGH);
}

static bool cameraInitWithFormat(pixformat_t format, framesize_t frameSize) {
    // Already in the requested format: only adjust framesize if possible.
    if (g_cameraReady && g_currentFormat == format) {
        if (format == PIXFORMAT_JPEG) {
            sensor_t* sensor = esp_camera_sensor_get();
            if (sensor) {
                return sensor->status.framesize == frameSize ||
                       sensor->set_framesize(sensor, frameSize) == 0;
            }
            return false;
        }
        return true;
    }

    if (g_cameraReady) {
        esp_camera_deinit();
        g_cameraReady = false;
        delay(50);
    }

    camera_config_t config = {};
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer = LEDC_TIMER_0;
    config.pin_d0 = Y2_GPIO_NUM;
    config.pin_d1 = Y3_GPIO_NUM;
    config.pin_d2 = Y4_GPIO_NUM;
    config.pin_d3 = Y5_GPIO_NUM;
    config.pin_d4 = Y6_GPIO_NUM;
    config.pin_d5 = Y7_GPIO_NUM;
    config.pin_d6 = Y8_GPIO_NUM;
    config.pin_d7 = Y9_GPIO_NUM;
    config.pin_xclk = XCLK_GPIO_NUM;
    config.pin_pclk = PCLK_GPIO_NUM;
    config.pin_vsync = VSYNC_GPIO_NUM;
    config.pin_href = HREF_GPIO_NUM;
    config.pin_sccb_sda = SIOD_GPIO_NUM;
    config.pin_sccb_scl = SIOC_GPIO_NUM;
    config.pin_pwdn = PWDN_GPIO_NUM;
    config.pin_reset = RESET_GPIO_NUM;
    // 16 MHz avoids 20 MHz harmonics landing directly on 2.4GHz Wi-Fi channels 1/6/11
    // (2420/2440/2460 MHz) via long extension ribbons, while cutting sensor heat ~20%.
    config.xclk_freq_hz = 16000000;
    config.pixel_format = format;
    // Allocate for the largest allowed JPEG, including later MCP resolution changes.
    config.frame_size = format == PIXFORMAT_JPEG && psramFound() ? FRAMESIZE_UXGA : frameSize;
    config.grab_mode = CAMERA_GRAB_LATEST;

    if (format == PIXFORMAT_JPEG) {
        if (psramFound()) {
            config.jpeg_quality = g_settings.jpegQuality;
            config.fb_count = 2;
            config.fb_location = CAMERA_FB_IN_PSRAM;
        } else {
            config.jpeg_quality = 12;
            config.fb_count = 1;
            config.fb_location = CAMERA_FB_IN_DRAM;
        }
    } else {
        // Grayscale / RGB for local inference — keep frame buffer small.
        config.jpeg_quality = 12;
        config.fb_count = 1;
        config.fb_location = psramFound() ? CAMERA_FB_IN_PSRAM : CAMERA_FB_IN_DRAM;
    }

    esp_err_t err = esp_camera_init(&config);
    if (err != ESP_OK) {
        // Seen when switching between photo and detection: the sensor stops answering, and neither
        // the driver's own 10 ms power pulse nor a restart revives it. Seconds without power do.
        Serial.printf("Camera not answering (0x%x); power-cycling it\n", err);
        sensorPowerOff();
        delay(kSensorRestMs);
        err = esp_camera_init(&config);
    }
    if (err != ESP_OK) {
        Serial.printf("Camera init failed (fmt=%d): 0x%x\n", (int)format, err);
        sensorPowerOff();  // stay unpowered until the next attempt
        g_initFailStreak++;
        if (g_initFailStreak >= 5) {
            Serial.println("Camera init failed 5 times, restarting...");
            delay(1000);
            ESP.restart();
        }
        return false;
    }

    g_initFailStreak = 0;
    if (!applyCameraSettings(g_settings)) {
        esp_camera_deinit();
        return false;
    }
    g_cameraReady = true;
    g_lastCameraUseMs = millis();
    g_currentFormat = format;
    Serial.printf("Camera ready: format=%d framesize=%d\n", (int)format, (int)frameSize);
    sensor_t* sensor = esp_camera_sensor_get();
    if (sensor->status.framesize != frameSize && sensor->set_framesize(sensor, frameSize) != 0) {
        esp_camera_deinit();
        g_cameraReady = false;
        return false;
    }
    return true;
}

bool cameraInit() {
    CameraLock lock;
    // Default path: JPEG for Telegram / monitor photos.
    framesize_t size = psramFound() ? FRAMESIZE_SVGA : FRAMESIZE_CIF;
    return cameraInitWithFormat(PIXFORMAT_JPEG, size);
}

void cameraSleep() {
    CameraLock lock;
    if (!g_cameraReady) return;
    esp_camera_deinit();
    g_cameraReady = false;
    g_activeQuality = -1;
    sensorPowerOff();
    Serial.println("Camera powered down (idle cooling & quiet RF)");
}

bool cameraCheckIdle(unsigned long idleMs) {
    CameraLock lock;
    if (!g_cameraReady) return false;
    if (millis() - g_lastCameraUseMs < idleMs) return false;
    cameraSleep();
    return true;
}

bool cameraIsAwake() {
    CameraLock lock;
    return g_cameraReady;
}

struct JpegSource {
    const camera_fb_t* frame = nullptr;
};

struct JpegLightSample : JpegSource {
    uint32_t sum[3] = {};
    uint32_t pixels = 0;
};

static size_t readJpegSample(void* arg, size_t index, uint8_t* buffer, size_t length) {
    const camera_fb_t* frame = static_cast<JpegSource*>(arg)->frame;
    if (index > frame->len) return 0;
    if (length > frame->len - index) length = frame->len - index;
    if (buffer) memcpy(buffer, frame->buf + index, length);
    return length;
}

static bool sumJpegSample(void* arg, uint16_t, uint16_t, uint16_t width, uint16_t height, uint8_t* data) {
    if (!data) return true;
    JpegLightSample& sample = *static_cast<JpegLightSample*>(static_cast<JpegSource*>(arg));
    const size_t pixels = (size_t)width * height;
    for (size_t i = 0; i < pixels; ++i) {
        for (int channel = 0; channel < 3; ++channel) sample.sum[channel] += data[i * 3 + channel];
    }
    sample.pixels += pixels;
    return true;
}

static bool jpegLightLevels(const camera_fb_t* frame, int levels[3]) {
    JpegLightSample sample;
    sample.frame = frame;
    // Decode tiles at 1/8 size; no full RGB image allocation in RAM/PSRAM.
    if (esp_jpg_decode(frame->len, JPG_SCALE_8X, readJpegSample, sumJpegSample,
                       static_cast<JpegSource*>(&sample)) != ESP_OK ||
        !sample.pixels) return false;
    for (int c = 0; c < 3; ++c) levels[c] = (sample.sum[c] * 16) / sample.pixels;
    return true;
}

int cameraRotation() {
    CameraLock lock;
    return g_rotationCw;
}

bool cameraSetRotation(int degreesCw) {
    if (degreesCw != 0 && degreesCw != 90 && degreesCw != 180 && degreesCw != 270) return false;
    CameraLock lock;
    g_rotationCw = degreesCw;
    return true;
}

struct JpegRotation : JpegSource {
    uint8_t* pixels = nullptr;  // rotated image, BGR order as fmt2jpg expects for RGB888
    int width = 0;              // source size
    int height = 0;
    int degreesCw = 0;
};

static bool writeRotatedTile(void* arg, uint16_t x, uint16_t y, uint16_t width, uint16_t height, uint8_t* data) {
    if (!data) return true;
    JpegRotation& job = *static_cast<JpegRotation*>(static_cast<JpegSource*>(arg));
    const int outWidth = job.degreesCw == 180 ? job.width : job.height;
    for (int row = 0; row < height; ++row) {
        const int sy = y + row;
        for (int column = 0; column < width; ++column, data += 3) {
            const int sx = x + column;
            if (sx >= job.width || sy >= job.height) continue;
            int dx = job.width - 1 - sx, dy = job.height - 1 - sy;  // 180
            if (job.degreesCw == 90) { dx = job.height - 1 - sy; dy = sx; }
            else if (job.degreesCw == 270) { dx = sy; dy = job.width - 1 - sx; }
            uint8_t* out = job.pixels + ((size_t)dy * outWidth + dx) * 3;
            out[0] = data[2];
            out[1] = data[1];
            out[2] = data[0];
        }
    }
    return true;
}

struct JpegOutput {
    uint8_t* data = nullptr;
    size_t length = 0;
    size_t capacity = 0;
    bool failed = false;
};

static size_t appendJpeg(void* arg, size_t, const void* data, size_t length) {
    JpegOutput& output = *static_cast<JpegOutput*>(arg);
    if (output.failed || !data || !length) return 0;
    if (output.length + length > output.capacity) {
        const size_t capacity = output.length + length + 64 * 1024;
        uint8_t* grown = (uint8_t*)ps_realloc(output.data, capacity);
        if (!grown) { output.failed = true; return 0; }
        output.data = grown;
        output.capacity = capacity;
    }
    memcpy(output.data + output.length, data, length);
    output.length += length;
    return length;
}

// fmt2jpg scale: 1..100, larger is better. 75 is a quarter smaller than 85 on a noisy night photo.
static constexpr int kRotatedJpegQuality = 75;
static camera_fb_t g_uprightFrame = {};

void cameraPhotoReturn(camera_fb_t* frame) {
    if (frame != &g_uprightFrame) {
        if (frame) esp_camera_fb_return(frame);
        return;
    }
    free(g_uprightFrame.buf);
    g_uprightFrame.buf = nullptr;
    g_uprightFrame.len = 0;
}

// The OV2640 cannot turn 90 degrees itself, so decode, rotate and re-encode in PSRAM. If memory
// runs out the original is returned: a sideways alert photo is better than none.
static camera_fb_t* uprightPhoto(camera_fb_t* frame) {
    if (g_rotationCw == 0) return frame;
    const unsigned long started = millis();
    JpegRotation job;
    job.frame = frame;
    job.width = frame->width;
    job.height = frame->height;
    job.degreesCw = g_rotationCw;
    const size_t bytes = (size_t)job.width * job.height * 3;
    job.pixels = (uint8_t*)ps_realloc(nullptr, bytes);
    if (!job.pixels) {
        Serial.printf("Photo rotation skipped: no memory for %u bytes\n", (unsigned)bytes);
        return frame;
    }
    const bool sideways = job.degreesCw != 180;
    const int outWidth = sideways ? job.height : job.width;
    const int outHeight = sideways ? job.width : job.height;
    JpegOutput output;
    const bool ok = esp_jpg_decode(frame->len, JPG_SCALE_NONE, readJpegSample, writeRotatedTile,
                                   static_cast<JpegSource*>(&job)) == ESP_OK &&
        fmt2jpg_cb(job.pixels, bytes, outWidth, outHeight, PIXFORMAT_RGB888, kRotatedJpegQuality,
                   appendJpeg, &output) &&
        !output.failed && cameraJpegLooksComplete(output.data, output.length);
    free(job.pixels);
    if (!ok) {
        free(output.data);
        Serial.println("Photo rotation failed; keeping the original");
        return frame;
    }
    cameraPhotoReturn(&g_uprightFrame);  // drop a copy the caller never gave back
    g_uprightFrame = *frame;
    g_uprightFrame.buf = output.data;
    g_uprightFrame.len = output.length;
    g_uprightFrame.width = outWidth;
    g_uprightFrame.height = outHeight;
    esp_camera_fb_return(frame);
    Serial.printf("Photo rotated %d deg: %u bytes in %lums\n", job.degreesCw,
                  (unsigned)output.length, millis() - started);
    return &g_uprightFrame;
}

static camera_fb_t* captureSettledJpeg() {
    const unsigned long start = millis();
    unsigned long sampledAt = start - 500;
    int previous[3] = {-4096, -4096, -4096};
    int stable = 0;
    while (true) {
        camera_fb_t* frame = esp_camera_fb_get();
        if (!frame) return nullptr;
        if (frame->format != PIXFORMAT_JPEG) { esp_camera_fb_return(frame); return nullptr; }
        if (millis() - sampledAt >= 500) {
            int current[3];
            if (!jpegLightLevels(frame, current)) {
                esp_camera_fb_return(frame);
                Serial.println("Camera exposure sample decode failed");
                return nullptr;
            }
            bool unchanged = true;
            for (int c = 0; c < 3; ++c) unchanged &= abs(current[c] - previous[c]) <= 16;
            stable = unchanged ? stable + 1 : 0;
            memcpy(previous, current, sizeof(previous));
            sampledAt = millis();
        }
        const unsigned long elapsed = millis() - start;
        if ((elapsed >= 2000 && stable >= 3) || elapsed >= 10000) {
            Serial.printf("Camera AE/AWB %s after %lums: RGB=%d/%d/%d\n",
                          stable >= 3 ? "stable" : "time limit", elapsed,
                          previous[0] / 16, previous[1] / 16, previous[2] / 16);
            memcpy(g_lastJpegLevels, previous, sizeof(previous));
            g_haveJpegLevels = true;
            return frame;
        }
        esp_camera_fb_return(frame);
        delay(100);
    }
}

camera_fb_t* capturePhoto(framesize_t frameSize) {
    if (frameSize < FRAMESIZE_QVGA || frameSize > FRAMESIZE_UXGA) return nullptr;
    CameraLock lock;
    if (!psramFound() && frameSize > FRAMESIZE_CIF) frameSize = FRAMESIZE_CIF;
    // Rotating UXGA needs 5.8 MB, more than the whole PSRAM; XGA keeps the same field of view.
    if (g_rotationCw != 0 && frameSize == FRAMESIZE_UXGA) frameSize = FRAMESIZE_XGA;
    const bool needReinit = !g_cameraReady || g_currentFormat != PIXFORMAT_JPEG;
    if (needReinit) {
        if (!cameraInit()) {
            Serial.println("Failed to enter JPEG camera mode");
            return nullptr;
        }
    }

    sensor_t* sensor = esp_camera_sensor_get();
    if (sensor == nullptr) {
        Serial.println("Failed to get camera sensor");
        return nullptr;
    }

    const bool sizeChanged = sensor->status.framesize != frameSize;
    if (sizeChanged && sensor->set_framesize(sensor, frameSize) != 0) {
        Serial.println("Failed to set photo resolution");
        return nullptr;
    }

    // After live view the sensor still encodes at the stream quality; restore the saved one
    // and settle so buffered stream-quality frames are discarded.
    const bool qualityChanged = g_activeQuality != g_settings.jpegQuality;
    if (qualityChanged) {
        if (sensor->set_quality(sensor, g_settings.jpegQuality) != 0) {
            Serial.println("Failed to restore photo quality");
            return nullptr;
        }
        g_activeQuality = g_settings.jpegQuality;
    }

    // Fixed waits left the first image dark; wait for measured brightness/color convergence.
    const bool needsSettle = needReinit || sizeChanged || qualityChanged || g_settingsChanged;
    const int discardCount = 3;
    const int discardDelayMs = 80;
    const int settleMs = 50;

    for (int i = 0; i < discardCount; i++) {
        camera_fb_t* discard = esp_camera_fb_get();
        if (!discard) {
            Serial.println("JPEG camera warmup failed");
            return nullptr;
        }
        esp_camera_fb_return(discard);
        delay(discardDelayMs);
    }
    delay(settleMs);

    camera_fb_t* fb = needsSettle ? captureSettledJpeg() : esp_camera_fb_get();
    if (!fb || fb->format != PIXFORMAT_JPEG) {
        if (fb) esp_camera_fb_return(fb);
        Serial.println("Camera capture failed");
        return nullptr;
    }

    if (!needsSettle && g_haveJpegLevels) {
        int current[3];
        const bool sampled = jpegLightLevels(fb, current);
        bool lightChanged = false;
        if (sampled) {
            for (int c = 0; c < 3; ++c) lightChanged |= abs(current[c] - g_lastJpegLevels[c]) > 160;
        }
        if (!sampled || lightChanged) {
            esp_camera_fb_return(fb);
            if (!sampled) { Serial.println("Camera light sample failed"); return nullptr; }
            fb = captureSettledJpeg();
            if (!fb) return nullptr;
        } else memcpy(g_lastJpegLevels, current, sizeof(current));
    }

    Serial.printf("Photo captured: %u bytes (%dx%d)\n", fb->len, fb->width, fb->height);
    g_lastCameraUseMs = millis();
    g_settingsChanged = false;
    return uprightPhoto(fb);
}

bool captureGray96(uint8_t* outBuf, size_t outBufLen) {
    if (!outBuf || outBufLen < (size_t)kMaxImageSize) {
        Serial.println("captureGray96: invalid buffer");
        return false;
    }
    CameraLock lock;

    const bool needReinit =
        !g_cameraReady || g_currentFormat != PIXFORMAT_GRAYSCALE;

    // Switch to grayscale only when not already in that mode.
    // Leave gray mode after capture (lazy restore) so continuous AI avoids thrashing.
    if (needReinit) {
        if (!cameraInitWithFormat(PIXFORMAT_GRAYSCALE, FRAMESIZE_96X96)) {
            Serial.println("Failed to enter grayscale camera mode");
            return false;
        }
    }

    const bool needsSettle = needReinit || g_settingsChanged;
    const int discardCount = needsSettle ? 20 : 1;
    const int discardDelayMs = needsSettle ? 100 : 30;
    const int settleMs = needsSettle ? 100 : 30;

    for (int i = 0; i < discardCount; i++) {
        camera_fb_t* discard = esp_camera_fb_get();
        if (!discard) {
            Serial.println("Grayscale camera warmup failed");
            return false;
        }
        esp_camera_fb_return(discard);
        delay(discardDelayMs);
    }
    delay(settleMs);

    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) {
        Serial.println("Grayscale capture failed");
        return false;
    }

    if (fb->format != PIXFORMAT_GRAYSCALE) {
        Serial.printf("Unexpected pixel format: %d\n", (int)fb->format);
        esp_camera_fb_return(fb);
        return false;
    }

    if (fb->width == kNumCols && fb->height == kNumRows) {
        size_t n = fb->len < (size_t)kMaxImageSize ? fb->len : (size_t)kMaxImageSize;
        memcpy(outBuf, fb->buf, n);
        if (n < (size_t)kMaxImageSize) {
            memset(outBuf + n, 0, (size_t)kMaxImageSize - n);
        }
    } else if (fb->width > kNumCols && fb->height > kNumRows) {
        // Box-downsample larger grayscale frame to 96x96.
        for (int y = 0; y < kNumRows; y++) {
            int y0 = (y * fb->height) / kNumRows;
            int y1 = ((y + 1) * fb->height) / kNumRows;
            if (y1 <= y0) y1 = y0 + 1;
            for (int x = 0; x < kNumCols; x++) {
                int x0 = (x * fb->width) / kNumCols;
                int x1 = ((x + 1) * fb->width) / kNumCols;
                if (x1 <= x0) x1 = x0 + 1;
                uint32_t sum = 0;
                int count = 0;
                for (int sy = y0; sy < y1; sy++) {
                    for (int sx = x0; sx < x1; sx++) {
                        sum += fb->buf[sy * fb->width + sx];
                        count++;
                    }
                }
                outBuf[y * kNumCols + x] = (uint8_t)(sum / (count > 0 ? count : 1));
            }
        }
    } else {
        int startx = (fb->width - kNumCols) / 2;
        int starty = (fb->height - kNumRows) / 2;
        if (startx < 0) startx = 0;
        if (starty < 0) starty = 0;

        int post = 0;
        for (int y = 0; y < kNumRows; y++) {
            for (int x = 0; x < kNumCols; x++) {
                int srcY = starty + y;
                int srcX = startx + x;
                if (srcY >= fb->height) srcY = fb->height - 1;
                if (srcX >= fb->width) srcX = fb->width - 1;
                outBuf[post++] = fb->buf[srcY * fb->width + srcX];
            }
        }
    }

    Serial.printf("Gray96 captured: %dx%d len=%u reinit=%d (stay gray until JPEG needed)\n",
                  fb->width, fb->height, fb->len, needReinit ? 1 : 0);
    esp_camera_fb_return(fb);
    rotateSquareGray(outBuf, kNumCols, g_rotationCw);
    g_settingsChanged = false;
    // Intentionally do NOT restore JPEG here — capturePhoto()/cameraInit() switch on demand.
    return true;
}

static framesize_t g_streamFrameSize = kStreamFrameSize;

framesize_t cameraStreamFrameSize() {
    CameraLock lock;
    return g_streamFrameSize;
}

void cameraSetStreamFrameSize(framesize_t size) {
    CameraLock lock;
    g_streamFrameSize = size;  // the next live frame switches the sensor
}

static unsigned long g_streamBadFrames = 0;
static constexpr int kStreamFrameAttempts = 2;

bool cameraJpegLooksComplete(const uint8_t* data, size_t length) {
    if (!data || length < 4 || data[0] != 0xFF || data[1] != 0xD8) return false;
    size_t end = length;
    for (int padding = 0; padding < 64 && end > 2 && data[end - 1] == 0x00; ++padding) --end;
    return data[end - 2] == 0xFF && data[end - 1] == 0xD9;
}

unsigned long cameraStreamBadFrames() {
    CameraLock lock;
    return g_streamBadFrames;
}

bool cameraStreamFrame(uint8_t*& buffer, size_t& capacity, size_t& length) {
    CameraLock lock;
    const framesize_t size = psramFound() ? g_streamFrameSize : FRAMESIZE_CIF;
    if (!g_cameraReady || g_currentFormat != PIXFORMAT_JPEG) {
        if (!cameraInitWithFormat(PIXFORMAT_JPEG, size)) return false;
    }
    sensor_t* sensor = esp_camera_sensor_get();
    if (!sensor) return false;
    const bool sizeChanged = sensor->status.framesize != size;
    if (sizeChanged && sensor->set_framesize(sensor, size) != 0) return false;
    const bool qualityChanged = g_activeQuality != kStreamJpegQuality;
    if (qualityChanged) {
        if (sensor->set_quality(sensor, kStreamJpegQuality) != 0) return false;
        g_activeQuality = kStreamJpegQuality;
    }
    if (sizeChanged || qualityChanged) {
        // Drop one buffered frame encoded with the previous resolution/quality.
        if (camera_fb_t* stale = esp_camera_fb_get()) esp_camera_fb_return(stale);
    }
    camera_fb_t* fb = nullptr;
    // A truncated or garbled frame (e.g. a DMA hiccup) is dropped and grabbed once more,
    // so viewers never get a broken picture.
    for (int attempt = 0; attempt < kStreamFrameAttempts; ++attempt) {
        fb = esp_camera_fb_get();
        if (!fb) return false;
        if (fb->format != PIXFORMAT_JPEG || cameraJpegLooksComplete(fb->buf, fb->len)) break;
        ++g_streamBadFrames;
        esp_camera_fb_return(fb);
        fb = nullptr;
    }
    if (!fb) return false;
    bool ok = fb->format == PIXFORMAT_JPEG && fb->len > 0;
    if (ok && fb->len > capacity) {
        // Grow only; the stream reuses one buffer so frames never wait on the network
        // while holding a camera frame buffer.
        uint8_t* grown = (uint8_t*)ps_realloc(buffer, fb->len);
        if (grown) {
            buffer = grown;
            capacity = fb->len;
        } else ok = false;
    }
    if (ok) {
        memcpy(buffer, fb->buf, fb->len);
        length = fb->len;
        g_lastCameraUseMs = millis();
    }
    esp_camera_fb_return(fb);
    return ok;
}
