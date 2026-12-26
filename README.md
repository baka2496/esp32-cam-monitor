# ESP32-CAM 隱蔽遠端監控（Telegram Bot ＋ 區網 MCP ＋ 人物偵測 ＋ 即時串流）

![ESP32-CAM](https://img.shields.io/badge/Hardware-ESP32--CAM_(OV2640)-E7352C?logo=espressif&logoColor=white)
![PlatformIO](https://img.shields.io/badge/PlatformIO-C%2B%2B-FF7F00?logo=platformio&logoColor=white)
![MCP](https://img.shields.io/badge/MCP-9_Tools_(Streamable_HTTP)-10B981)
![Telegram](https://img.shields.io/badge/Telegram-Bot_%2B_Mini_App-26A5E4?logo=telegram&logoColor=white)

> **燒錄後只需供電與 Wi-Fi，免電腦中繼即可用 Telegram Bot 或同區網 AI 助理（MCP／Hermes Agent）拍照、夜間增亮、板端人物偵測與手機即時看畫面；開機第一步即強制熄滅所有板上燈號。**

![ESP32-CAM 隱蔽遠端監控系統架構](docs/overview.png)

## 核心亮點一目了然

| 特色 | 說明 |
| --- | --- |
| **隱蔽無燈設計** | 開機第一步就把板上閃光燈（`GPIO4`）與紅色指示燈（`GPIO33`）強制關閉，之後任何操作都不會亮燈（CI Host Check 自動把關防回歸）。 |
| **雙入口共用設定** | 同時支援 **Telegram Bot** 與同區網 **MCP Server（9 個工具）**，兩邊調過的畫質、監控間隔與偵測門檻會自動存進 NVS，重開機仍保留。 |
| **板端離線人物偵測** | 內建 TinyML TFLite 人物偵測（96×96 灰階），不需要雲端 AI API 也能偵測人物並推播 VGA 警報照。 |
| **夜間模式與自適應串流** | 支援 `/night`（增益上限 128x）與 `/live` 密碼保護區網即時串流（可自動依網速在 VGA／HVGA／QVGA 間升降級）。 |
| **電腦端進階選配** | 附 `tailscale_stream_proxy.py`：讓多人同時看串流，Telegram Mini App 可 1x–3x 縮放。 |

```mermaid
flowchart LR
    CAM["ESP32-CAM (OV2640)
強制關燈 · NVS設定 · TFLite人物偵測"]
    CAM <-->|"斜線指令 / 拍照警報"| TG["Telegram Bot
(或與 Hermes 共用 Bot)"]
    CAM <-->|"同區網 Streamable HTTP
9 個 MCP 工具"| AI["AI 助理 / Hermes Agent"]
    CAM -->|"區網密碼串流 :81"| PROXY["選配：電腦端代理
Tailscale 分流 + Mini App 縮放"]
```

## 快速開始

準備 ESP32-CAM（AI-Thinker／OV2640，建議有 PSRAM）、燒錄底板、WiFi，以及 [PlatformIO](https://platformio.org/)。

### 1. 設定連線

首次設定才複製；已有 `src/config.h` 時保留原檔：

```powershell
Copy-Item src/config.h.example src/config.h
```

在 `src/config.h` 填入 WiFi 與 [Telegram Bot](https://core.telegram.org/bots#how-do-i-create-a-bot) 資料：

```cpp
#define WIFI_SSID "你的WiFi名稱"
#define WIFI_PASSWORD "你的WiFi密碼"
#define BOT_TOKEN "你的Bot Token"
#define CHAT_ID "你的Chat ID"
#define MCP_AUTH_TOKEN ""  // 要啟用 MCP，填入獨立隨機金鑰，至少 32 字元
#define STREAM_TOKEN ""    // 要啟用即時影片，填入隨機觀看密碼，至少 16 字元
#define DEVICE_NAME ""     // 選填顯示名稱，例如「客廳」；主機名稱仍自動產生
```

MCP 金鑰可用 `python -c "import secrets; print(secrets.token_hex(32))"` 產生，不要沿用 Telegram Token。空白、少於 32 字元或未設定時，只關閉 MCP。即時影片密碼用 `python -c "import secrets; print(secrets.token_hex(16))"` 產生；空白或少於 16 字元時只關閉即時影片。

`config.h` 已排除版控。其餘預設值見 [`config.h.example`](src/config.h.example)。

### 2. 編譯與燒錄

```powershell
pio run
pio run -t upload
pio device monitor --port COM3 --baud 115200
```

預設埠 `COM3`。啟動成功後，Telegram 會收到開機訊息；Serial 顯示板子 IP。

建置固定使用 `espressif32@6.12.0`、Arduino 2.x 與 `huge_app.csv`，請保留 [`platformio.ini`](platformio.ini) 設定。燒錄後只需供電和 WiFi，不需要電腦當中繼。

## Telegram／MCP 功能對照

Telegram 只接受 `CHAT_ID`，照片固定傳到該 chat。MCP 共 **9 個工具**：

| 功能 | Telegram | MCP |
|------|----------|-----|
| 拍照回傳 | `/photo [解析度]` | `camera_capture`：回圖給 Agent |
| 拍照傳 Telegram | `/photo [解析度]` | `camera_send_telegram`：回傳送達結果；照片下方會寫是誰下的指令，加 `test: true` 則標成「測試照片」 |
| 調畫質並保存 | `/camera <JSON>` | `camera_configure` |
| 調監控／AI 開關及間隔並保存 | `/monitor <JSON>` | `monitor_configure` |
| 立即偵測一次、取得分數 | `/detect` | `detection_run` |
| 查最近偵測結果與時間 | `/detect_status` | `detection_status` |
| 調人物門檻、警報冷卻並保存 | `/detect_config <JSON>` | `detection_configure` |
| 完整設定、記憶體及錯誤紀錄 | `/status` | `camera_status` |
| 操作說明 | `/start` | `tools/list` |
| 夜間／白天模式 | `/night`、`/day` | `camera_configure` 的 `preset` |
| 即時影片連結 | `/live` | `live_view_link`（含觀看密碼，只給本人） |

原有指令保留：`/monitor_on`、`/monitor_off`、`/monitor_interval <秒>`、`/ai_on`、`/ai_off`、`/ai_interval <秒>`。

拍照解析度：`vga`＝640×480、`svga`＝800×600（預設）、`xga`＝1024×768、`uxga`＝1600×1200。MCP 使用 `resolution` 參數；無 PSRAM 時降為 CIF（400×296）。

### 設定參數

Telegram 的 JSON 與 MCP 的 `arguments` 使用相同欄位。三個設定工具至少提供一項；沒傳的欄位保持原值。以下為尚未保存設定時的預設值。

| 設定 | 欄位 | 範圍／預設 |
|------|------|------------|
| 相機 | `brightness`、`contrast`、`saturation` | 整數 -2～2，預設 0 |
| 相機 | `exposure_level` | 整數 -2～2，預設 +1 |
| 相機 | `gain_ceiling` | 0＝2x、1＝4x、2＝8x、3＝16x（預設）、4＝32x、5＝64x、6＝128x |
| 相機 | `manual_exposure` | 0＝自動曝光（預設）；1～1200＝固定曝光，越大越亮但移動越糊 |
| 相機 | `preset` | `night`（曝光 +2、增益 128x、自動曝光）或 `day`（+1、16x）；必須單獨送 |
| 相機 | `jpeg_quality` | 整數 8～20，預設 8；越小越清楚、檔案越大 |
| 相機 | `stream_size` | 只影響即時影片：`auto`（預設，自動）、`vga`（640×480）、`hvga`（480×320，每張小約 4 成）、`qvga`（320×240，每張小約 6 成）；必須單獨送，另外保存，舊韌體不受影響。照片與警報仍是原尺寸 |
| 相機 | `rotate_cw` | `0`、`90`、`180`、`270`：照片、警報與人物模型的畫面順時針轉幾度；必須單獨送，另外保存。首次預設取自 `config.h` 的 `CAMERA_ROTATE_CW`（0）。不影響即時影片（由電腦端 `--rotate` 轉）；有轉向時 `uxga` 改拍 `xga`（記憶體不夠轉） |
| 監控 | `monitor_enabled`、`ai_enabled` | `true`／`false`，預設關閉 |
| 監控 | `monitor_interval_sec`、`ai_interval_sec` | 整數 3～86400 秒，預設各 10 秒 |
| 偵測 | `person_min_score`、`person_score_margin` | 數值 0～1，預設 0.7／0.2 |
| 偵測 | `alert_cooldown_sec` | 整數 0～86400 秒，預設 0＝關閉冷卻 |

預設曝光、增益與白平衡持續自動調整。提高增益上限會增加雜點，請以實拍比較。

### 即時影片

`/live` 回傳 `http://<板子IP>:81/?key=<STREAM_TOKEN>`，用手機瀏覽器開啟即可（預設 `auto`：連續約 2 秒低於每秒 10 張就縮小一級；連續約 6 秒高於每秒 12 張就試著放大一級，放大後變慢就退回，而且下次要等兩倍時間才再試，最多等 2 分鐘。也可用 `stream_size` 固定成 VGA／HVGA／QVGA。網路夠快時最多約每秒 30 張；2026-12-14 板子在路由器旁實測 VGA 每秒 17～21 張、HVGA 22 張、QVGA 23 張）。影片固定用壓縮等級 12，照片與警報畫質不受影響。WiFi 慢時會明顯卡頓（實測 ping 100ms 以上的網路約每秒 0.3～0.6 張）。限制：

- 只接受同一子網的裝置（403），密碼錯誤回 401；同時只能一個裝置看（503）。
- 觀看時暫停定期拍照與人物偵測，`/detect` 會回報忙碌；關掉頁面即恢復。
- 連結含密碼，請勿轉傳；HTTP 未加密，**勿轉發上網**。

### Telegram 範例

```text
/photo uxga
/night
/live
/camera {"exposure_level":1,"gain_ceiling":3,"jpeg_quality":8}
/monitor {"monitor_enabled":true,"monitor_interval_sec":30,"ai_enabled":false}
/detect_config {"person_min_score":0.7,"person_score_margin":0.2,"alert_cooldown_sec":30}
/detect
/detect_status
/status
```

## 接入 MCP

Agent 必須位於板子的同一子網，支援 **Streamable HTTP** 與自訂 `Authorization` header。每台網址為 `http://esp32cam-<設備ID>.local/mcp`，無法解析時改用 `http://<板子IP>/mcp`。

### 如何知道每台的名稱

名稱依完整 MAC 自動產生，重開機或 IP 改變也不變，**不用查看燒錄內容**：

- **Telegram 開機訊息**：直接列出設備名稱、ID、主機名稱與 MCP 網址。
- **Telegram `/status`**：隨時查詢名稱與目前 IP；所有訊息和照片也標示設備。
- **MCP `camera_status`**：回傳 `device_id`、`device_name`、`hostname`、`mcp_url`、`mcp_ip_url`。
- **Serial 115200**：啟動時列出相同連線資訊；mDNS 公告也包含設備 ID 與 `/mcp` 路徑。

可在 `config.h` 選填 `DEVICE_NAME` 為「客廳」等顯示名稱，不影響唯一主機名稱。多台分別加入 Agent，使用不同連線名稱與各自 MCP 金鑰；Telegram 控制需每台使用不同 Bot Token，可共用同一 `CHAT_ID`。

舊版固定的 `esp32cam.local` 已改為各台名稱，既有客戶端需更新 URL。

### Agent 連線範例

支援以下格式的客戶端，可使用 [`mcp.config.example.json`](mcp.config.example.json)。以下網址是範例，改成開機訊息中的實際網址，金鑰則填各台已燒錄的 `MCP_AUTH_TOKEN`；只有一台時保留一筆即可：

```json
{
  "mcpServers": {
    "living_room": {
      "type": "http",
      "url": "http://esp32cam-246f28a1b2c3.local/mcp",
      "headers": {
        "Authorization": "Bearer REPLACE_WITH_LIVING_ROOM_MCP_AUTH_TOKEN"
      }
    },
    "entrance": {
      "type": "http",
      "url": "http://esp32cam-246f28d4e5f6.local/mcp",
      "headers": {
        "Authorization": "Bearer REPLACE_WITH_ENTRANCE_MCP_AUTH_TOKEN"
      }
    }
  }
}
```

各 Agent 的設定格式可能不同；表單欄位填 Streamable HTTP、上述 URL 與 `Authorization: Bearer <金鑰>`。僅支援 stdio 或舊版 SSE 的客戶端無法直接連線；本服務無 OAuth、SSE 或 session。

本機若有 `mcp.local.json`，它是含金鑰的私有連線檔，不會自動替 Agent 註冊，**不可公開**。新增 Agent 可沿用現有金鑰；修改板端金鑰才需重燒，並同步更新客戶端。

連線後以 `tools/list` 取得 9 個工具及參數。以下為完整 `tools/call` 請求範例；使用 Agent 工具介面時，提供工具名稱與參數即可：

```json
{
  "jsonrpc": "2.0",
  "id": 1,
  "method": "tools/call",
  "params": {
    "name": "camera_capture",
    "arguments": {"resolution": "uxga"}
  }
}
```

**MCP 使用未加密 HTTP，僅限可信任區網，勿轉發上網。** 外網雲端 Agent 無法直接接入。

## 交給 Hermes Agent 控制（共用同一個 Telegram Bot）

已經有 Hermes Agent 接 Telegram 時，不必再開新 Bot：

1. `config.h` 的 `BOT_TOKEN` 填 **Hermes 正在用的 Bot Token**、`CHAT_ID` 填你的聊天 ID，並設 `#define TELEGRAM_COMMANDS 0`（只發送）。板子只負責發開機訊息、人物警報與定期照片，**不會去收訊息**，所以不會搶走 Hermes 的訊息。
2. 填好 `MCP_AUTH_TOKEN`（≥32 字元）與 `STREAM_TOKEN`（≥16 字元）後燒錄，從開機訊息拿到板子 IP。
3. 在跑 Hermes 的電腦（需與板子同一個 WiFi）加入 MCP。出現「API key / Bearer token」時貼上 `MCP_AUTH_TOKEN`（輸入不會顯示；Hermes 存在自己的 `.env`，設定檔只放 `${MCP_ESP32CAM_API_KEY}` 參照）：

```powershell
hermes mcp add esp32cam --url http://<板子IP>/mcp --auth header
hermes mcp test esp32cam
```

之後在 Telegram 直接跟 Hermes 說「拍一張」「開夜間模式」「給我即時影片連結」「開人物偵測」，Hermes 會呼叫對應的 MCP 工具。`/photo` 這類斜線指令不再由板子處理。

**注意**：`TELEGRAM_COMMANDS 1` 時千萬不要填 Hermes 的 Token——兩邊同時收訊息，Telegram 只會把每則訊息交給其中一邊，指令會隨機遺失。建議在路由器把板子 IP 設成固定，Hermes 的網址才不會失效。

## 電腦端：影片分享

電腦上跑一個背景程式（只綁 `127.0.0.1`）：

- `tools/tailscale_stream_proxy.py`（`127.0.0.1:8181`，給 Tailscale Serve 用）：只跟板子拿**一份**影片，再分給所有觀看者。板子一次只能一個觀看者，有了它大家可以同時看；沒人需要影片 5 秒後就放開板子。觀看密碼在電腦端檢查（錯誤回 401）；慢的裝置會跳到最新畫面，不會越看越延遲。
- 電腦要開著才有作用。影片順不順主要看板子的 Wi‑Fi（實測 -77 dBm 時每秒約 1～12 張，起伏很大）。

## 保存、偵測與拍攝行為

- **設定保存**：相機參數、監控／AI 開關及間隔、人物門檻與冷卻自動存入 NVS。已保存的開關若為開啟，重開機會恢復監控；保存失敗會回報並保留原設定。
- **結果紀錄**：偵測結果與健康紀錄重開機即清空，時間以本次開機後秒數表示。狀態包含最近嘗試、成功及歷史錯誤；偵測失敗會明確回報，不當成「無人」。
- **人物警報**：本地 TFLite `person_detection` 使用 96×96 灰階，只有 `person >= person_min_score` 且 `person > no_person + person_score_margin` ，而且**緊接著再拍一張也判定有人**，才發警報（多等約 7～10 秒，擋掉偶發的單張誤判）。畫面偏暗時先拉亮（最多 8 倍）再判斷。
- **減少誤報**：① 太暗（只剩一點光）就不判斷、不通知；全黑時就算有人也不會通知，要夜間偵測請補光或調高增益。② 記住最近 4 種平常的畫面，畫面沒變就不通知，所以掛著的衣服不會一直被當成人。新畫面連續 3 次沒動就算平常（預設間隔約 1 分鐘），因此**站著完全不動的人只會在剛出現時通知**；剛開啟偵測時看到的第一張也算平常。鏡頭被移動或換燈光後，偶爾仍可能誤報一次。
- **警報照片**：VGA，與模型輸入不是同一幀；送達後才開始冷卻，失敗則等 30 秒重試。
- **立即偵測**：`/detect`／`detection_run` 只回傳判斷、分數與時間，不改排程、不自動發警報。尚無結果時 `available=false`；失敗時 `success=false`，判斷與分數為 `null`。`too_dark=true` 表示太暗沒有判斷；`scene_changed=false` 表示畫面跟平常一樣，排程偵測不會為它發警報。
- **操作等待**：兩入口共用完成後 3 秒操作間隔，狀態／結果／說明查詢不受限。拍照可能等待曝光穩定約 2～10 秒，超時則回最新照片；AI、Telegram 與拍照依序執行，MCP 客戶端逾時建議至少 60 秒。
- **硬體限制**：固定鏡頭無法自動對焦；暗處可能有雜點或拖影，TinyML 也可能誤判。無 PSRAM 時，人物模型可能無法初始化。

WiFi 與金鑰仍由私有 `config.h` 設定，不提供遠端修改、燒錄、重啟或錄影；即時影片只在區網內觀看。Telegram 目前略過 TLS 憑證驗證，屬已知限制。

## 常見問題

| 現象 | 檢查方式 |
|------|----------|
| 找不到設備的 `.local` 名稱 | 從 Telegram 開機訊息或 `/status` 確認網址，或改用目前 IP |
| MCP 無法連線 | 確認供電、WiFi、金鑰已燒錄，且網路未隔離用戶端 |
| HTTP 401 | Bearer token 缺少或與板端不一致 |
| HTTP 403 | 來源非同子網，或 Host／Origin 不符；直接使用該台 IP 或唯一主機名稱 |
| HTTP 405 | 已通過認證，但用了非 POST 方法；`/mcp` 不是網頁 |
| `Busy`／逾時 | 等上次操作完成 3 秒，或調長客戶端逾時 |
| 有人卻沒收到通知 | 先看 `/photo`：畫面接近全黑就送 `/camera {"brightness":0,"contrast":0,"exposure_level":1,"gain_ceiling":6}`。再看 `/status` 的 Telegram 是否傳送失敗；Wi-Fi 低於 -80 dBm 時傳照片會很慢，把板子移近路由器 |
| 照片太暗／空房誤報 | 調整曝光／增益或偵測門檻，再用照片與分數確認；極暗仍需補光 |
| 開著偵測卻一直沒通知 | 送 `/detect`：顯示「太暗，無法判斷」就補光或調高增益；顯示「畫面跟平常一樣」表示那個東西沒有動過 |
| 照片歪了、躺著或上下顛倒 | 送 `/camera {"rotate_cw":270}`（或 90、180），不必重燒。人物模型只認得直立的人，方向錯了也會漏報 |
| 燒錄後沒反應 | 重上電，查看 Serial 115200 與 Telegram 開機訊息 |
| 燒錄底板 USB 插不進 | MB 底板多為 Micro USB，需 Micro USB **傳輸線**（只能充電的線不行） |
| 序列埠一直出現 `Camera probe failed … 0x105` 並重開 | 鏡頭沒回應。韌體會讓鏡頭斷電 3 秒重試，再失敗就斷電約 10 秒後重開；一直不行就拔掉電源 10 秒，再檢查排線卡扣 |
| 用延長排線後沒畫面 | 排線金屬面方向、卡扣是否壓緊；太長或摺到會雜訊或初始化失敗 |
| 即時影片打不開 | 手機需連同一個 WiFi，或在外面開 Tailscale；`/status` 看即時影片是否可用、是否有人在看 |
| 即時影片整面彩色雜訊 | 多半是房間太暗：鏡頭沒有補光，增益把雜點放大（2026-12-14 實測：最大曝光仍全黑，板子沒重開、無低電壓）。開燈即可；不要把 XCLK 改成 10 MHz（實測影格溢位、完全出不了畫面）。截斷或壞掉的影格會自動丟掉重抓，序列埠每 50 張印出 `bad frames dropped` 次數 |
| 開機瞬間有微光 | 上電到程式執行前燈號不受控，建議用黑膠帶遮住 LED |

## 開發與驗證

```bash
pio run
python test/run_host_checks.py
uv run --no-project --with mcp==2.3.0 test/check_mcp_sdk.py
```

Host checks 需 `g++`（或用 `CXX` 指定編譯器，例如 Windows 上 `CXX="py -m ziglang c++"`），以真實 C++ 搭配硬體替身驗證 Telegram／MCP 對齊、保存及錯誤處理；官方 SDK 測試驗證 9 工具與完整圖片往返。Windows 可在 WSL 執行 host checks，目前 SDK 測試使用 `Ubuntu-24.04`。GitHub Actions 每次 push 會跑 `pio run` 與 host checks。

這些測試不代表實機畫質或真人辨識準度已驗證。模組說明及既有實機證據見 [`tasks/todo.md`](tasks/todo.md)，專案規範見 [`AGENTS.md`](AGENTS.md)。
