#pragma once

// Starts the LAN live-view server on port 81 when STREAM_TOKEN is configured.
// Runs in esp_http_server's own task; camera access goes through the shared camera lock.
bool streamInit();
