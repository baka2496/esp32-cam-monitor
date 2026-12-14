#pragma once

#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>
#include <esp_camera.h>

// LAN-only MJPEG live view on its own port, so the MCP server on port 80 stays unchanged.
constexpr int kStreamPort = 81;
constexpr size_t kMinStreamTokenLength = 16;
constexpr unsigned long kStreamFrameIntervalMs = 33;  // about 30 frames per second at most
extern const char kStreamBoundary[];

// STREAM_TOKEN in config.h must be at least 16 characters; otherwise live view is off.
bool streamEnabled();
// Disable modem sleep while actively streaming live video so packets are never delayed.
void streamPrepareWiFi();
// Re-enable light modem sleep when nobody is watching to cut idle heat and power draw.
void streamIdleWiFi();
// One viewer at a time: a second viewer would halve the frame rate for both.
bool streamTryAcquire();
void streamRelease();
bool streamActive();

bool streamTokenMatches(const char* candidate);
// Addresses are in the same byte order as IPAddress' uint32_t (network order).
bool streamSameSubnet(uint32_t remote, uint32_t local, uint32_t mask);

String streamBaseUrl();        // http://<ip>:81/ without the key, safe for status output
String streamViewerUrl();      // full LAN link with ?key=, only sent to the authorized Telegram chat
String streamRemoteViewerUrl();  // optional HTTPS remote link (e.g. Tailscale Serve) with ?key=

// Writes the multipart part header for one JPEG; returns the header length (0 if it does not fit).
size_t streamPartHeader(char* out, size_t size, size_t jpegLength);
const char* streamPageHtml();

// Automatic live-view size ("auto", the default): like a video app on a slow network,
// shrink the picture when frames take too long, and probe a bigger size when it is smooth.
// A smaller picture does not always help (on this board latency often dominates, not
// bandwidth), so growing is tried rather than predicted; a probe that turns slow is undone
// and the next probe waits twice as long (up to kStreamMaxGrowWaitMs).
// Level 0 = VGA 640x480, 1 = HVGA 480x320, 2 = QVGA 320x240.
constexpr int kStreamLevels = 3;
constexpr unsigned long kStreamSlowFrameMs = 100;   // slower than ~10 fps: shrink
constexpr unsigned long kStreamFastFrameMs = 80;    // ~12 fps or better: try one size bigger
constexpr unsigned long kStreamShrinkAfterMs = 2000;  // slow for this long before shrinking
constexpr unsigned long kStreamGrowAfterMs = 6000;    // fast for this long before probing bigger
constexpr unsigned long kStreamMaxGrowWaitMs = 120000;
constexpr unsigned long kStreamProbeWindowMs = 15000;  // a shrink this soon after growing = failed probe
framesize_t streamLevelSize(int level);
int streamSizeLevel(framesize_t size);  // unknown sizes count as VGA
bool streamAutoSize();
void streamSetAutoSize(bool enabled);

class StreamAdapter {
public:
    void reset(int level, unsigned long now);
    // Feed the time since the previous delivered frame; returns the level for the next frame.
    int onFrame(unsigned long frameMs, unsigned long now);
    int level() const { return level_; }
    float averageMs() const { return averageMs_; }

private:
    void change(int level, unsigned long now);
    int level_ = 0;
    float averageMs_ = -1;
    unsigned long growWaitMs_ = kStreamGrowAfterMs, grewAt_ = 0;
    bool probing_ = false;
    unsigned long slowSince_ = 0, fastSince_ = 0;
    bool slow_ = false, fast_ = false;
};
