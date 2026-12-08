#pragma once

#include <Arduino.h>
#include <stddef.h>
#include <stdint.h>

// LAN-only MJPEG live view on its own port, so the MCP server on port 80 stays unchanged.
constexpr int kStreamPort = 81;
constexpr size_t kMinStreamTokenLength = 16;
constexpr unsigned long kStreamFrameIntervalMs = 100;  // about 10 frames per second at most
extern const char kStreamBoundary[];

// STREAM_TOKEN in config.h must be at least 16 characters; otherwise live view is off.
bool streamEnabled();
// Call after WiFi.mode(): modem power save delays packets until the next beacon,
// which throttles live video. Costs some power; the board runs on USB anyway.
void streamPrepareWiFi();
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
