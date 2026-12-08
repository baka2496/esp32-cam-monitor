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
h1{font-size:18px;margin:4px 0 10px}
img{display:block;width:100%;height:auto;background:#000;border-radius:6px;min-height:180px}
p{font-size:14px;line-height:1.5;color:#bbb;margin:10px 0 0}
#s{color:#9fd49f}
</style></head><body><main>
<h1>即時影片</h1>
<img id="v" alt="即時影片畫面">
<p id="s">連線中…</p>
<p>只在同一個 WiFi 能看；同時只能一個裝置觀看。觀看時暫停人物偵測與定期拍照，關掉這個頁面就會恢復。</p>
</main><script>
var v=document.getElementById('v'),s=document.getElementById('s');
function go(){v.src='/stream'+location.search+(location.search?'&':'?')+'t='+Date.now();}
setInterval(function(){if(v.naturalWidth&&s.textContent==='連線中…')s.textContent='直播中';},1000);
v.onerror=function(){s.textContent='連線中斷，2 秒後重試（可能有其他裝置正在觀看）';setTimeout(go,2000);};
go();
</script></body></html>)html";
}
