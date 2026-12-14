#include "stream_logic.h"
#include "config.h"
#include <WiFi.h>
#ifdef ESP32
#include <esp_wifi.h>
#endif
#include <atomic>
#include <string.h>

#ifndef STREAM_TOKEN
#define STREAM_TOKEN ""
#endif
#ifndef STREAM_PUBLIC_BASE_URL
#define STREAM_PUBLIC_BASE_URL ""
#endif

const char kStreamBoundary[] = "esp32camframe";

namespace {
std::atomic<bool> viewerActive{false};
}

bool streamEnabled() { return strlen(STREAM_TOKEN) >= kMinStreamTokenLength; }

void streamPrepareWiFi() {
    WiFi.setSleep(false);
#ifdef ESP32
    esp_wifi_set_ps(WIFI_PS_NONE);
#endif
}

void streamIdleWiFi() {
    WiFi.setSleep(true);
#ifdef ESP32
    esp_wifi_set_ps(WIFI_PS_MIN_MODEM);
#endif
}

namespace {
std::atomic<bool> autoSize{true};
constexpr framesize_t kLevelSizes[kStreamLevels] = {FRAMESIZE_VGA, FRAMESIZE_HVGA, FRAMESIZE_QVGA};
}

framesize_t streamLevelSize(int level) {
    if (level < 0) level = 0;
    if (level >= kStreamLevels) level = kStreamLevels - 1;
    return kLevelSizes[level];
}

int streamSizeLevel(framesize_t size) {
    for (int level = 0; level < kStreamLevels; ++level) if (kLevelSizes[level] == size) return level;
    return 0;
}

bool streamAutoSize() { return autoSize.load(); }
void streamSetAutoSize(bool enabled) { autoSize.store(enabled); }

void StreamAdapter::reset(int level, unsigned long now) {
    change(level, now);
    growWaitMs_ = kStreamGrowAfterMs;
    probing_ = false;
}

void StreamAdapter::change(int level, unsigned long now) {
    level_ = level < 0 ? 0 : (level >= kStreamLevels ? kStreamLevels - 1 : level);
    averageMs_ = -1;
    slow_ = fast_ = false;
    slowSince_ = fastSince_ = now;
}

int StreamAdapter::onFrame(unsigned long frameMs, unsigned long now) {
    // Smooth over several frames: one late packet must not flip the size.
    averageMs_ = averageMs_ < 0 ? frameMs : averageMs_ * 0.8f + frameMs * 0.2f;
    const bool slow = averageMs_ > kStreamSlowFrameMs && level_ < kStreamLevels - 1;
    const bool fast = level_ > 0 && averageMs_ < kStreamFastFrameMs;
    if (slow != slow_) { slow_ = slow; slowSince_ = now; }
    if (fast != fast_) { fast_ = fast; fastSince_ = now; }
    // A probe that stayed smooth through its window succeeded: probe eagerly again.
    if (probing_ && now - grewAt_ >= kStreamProbeWindowMs) { probing_ = false; growWaitMs_ = kStreamGrowAfterMs; }
    if (slow_ && now - slowSince_ >= kStreamShrinkAfterMs) {
        if (probing_) {
            growWaitMs_ = growWaitMs_ * 2 > kStreamMaxGrowWaitMs ? kStreamMaxGrowWaitMs : growWaitMs_ * 2;
            probing_ = false;
        }
        change(level_ + 1, now);
    } else if (fast_ && now - fastSince_ >= growWaitMs_) {
        change(level_ - 1, now);
        probing_ = true;
        grewAt_ = now;
    }
    return level_;
}

bool streamTryAcquire() {
    bool expected = false;
    return viewerActive.compare_exchange_strong(expected, true);
}

void streamRelease() { viewerActive.store(false); }

bool streamActive() { return viewerActive.load(); }

bool streamTokenMatches(const char* candidate) {
    if (!streamEnabled() || !candidate) return false;
    const char* expected = STREAM_TOKEN;
    const size_t length = strlen(expected);
    if (strlen(candidate) != length) return false;
    volatile unsigned char difference = 0;
    for (size_t i = 0; i < length; ++i) difference |= candidate[i] ^ expected[i];
    return difference == 0;
}

bool streamSameSubnet(uint32_t remote, uint32_t local, uint32_t mask) {
    return mask != 0 && remote != 0 && (remote & mask) == (local & mask);
}

String streamBaseUrl() {
    return "http://" + WiFi.localIP().toString() + ":" + String(kStreamPort) + "/";
}

String streamViewerUrl() { return streamBaseUrl() + "?key=" + String(STREAM_TOKEN); }

String streamRemoteViewerUrl() {
    if (!streamEnabled()) return String();
    const char* raw = STREAM_PUBLIC_BASE_URL;
    if (!raw || strncmp(raw, "https://", 8) != 0) return String();
    size_t len = strlen(raw);
    while (len > 8 && raw[len - 1] == '/') --len;
    String base;
    for (size_t i = 0; i < len; ++i) base += raw[i];
    return base + "/?key=" + String(STREAM_TOKEN);
}

size_t streamPartHeader(char* out, size_t size, size_t jpegLength) {
    const int written = snprintf(out, size,
        "--%s\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
        kStreamBoundary, (unsigned)jpegLength);
    return written > 0 && (size_t)written < size ? (size_t)written : 0;
}

// The key never appears in the HTML: the page reuses its own query string.
const char* streamPageHtml() {
    return R"html(<!DOCTYPE html>
<html lang="zh-Hant"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta name="referrer" content="no-referrer">
<title>即時影片</title>
<style>
html,body{margin:0;background:#111;color:#eee;font-family:system-ui,-apple-system,"Noto Sans TC",sans-serif}
main{max-width:960px;margin:0 auto;padding:12px 16px}
.bar{display:flex;align-items:center;justify-content:space-between;margin:4px 0 10px}
h1{font-size:18px;margin:0}
button{background:#2b2b2b;color:#eee;border:1px solid #444;border-radius:6px;padding:6px 12px;font-size:13px;cursor:pointer}
img{display:block;width:100%;aspect-ratio:16/9;object-fit:cover;background:#000;border-radius:6px;min-height:180px}
p{font-size:14px;line-height:1.5;color:#bbb;margin:10px 0 0}
#s{color:#9fd49f}
</style></head><body><main>
<div class="bar"><h1>即時影片</h1><button id="r" type="button">🔄 重新連線</button></div>
<img id="v" alt="即時影片畫面">
<p id="s">連線中…</p>
<p>同時只能一個裝置觀看；觀看時暫停人物偵測與定期拍照，關掉這個頁面就會恢復。</p>
</main><script>
var v=document.getElementById('v'),s=document.getElementById('s'),r=document.getElementById('r'),wd=null;
function arm(){clearTimeout(wd);wd=setTimeout(function(){if(!v.naturalWidth){s.textContent='連線逾時，自動重連中…';go();}},12000);}
function go(){clearTimeout(wd);s.textContent='連線中…';v.removeAttribute('src');setTimeout(function(){v.src='/stream'+location.search+(location.search?'&':'?')+'t='+Date.now();arm();},150);}
v.onload=function(){clearTimeout(wd);s.textContent='直播中';};
setInterval(function(){if(v.naturalWidth&&s.textContent!=='直播中'){clearTimeout(wd);s.textContent='直播中';}},1000);
v.onerror=function(){clearTimeout(wd);s.textContent='連線中斷，2 秒後重試（可能有其他裝置正在觀看）';setTimeout(go,2000);};
r.onclick=go;
go();
</script></body></html>)html";
}
