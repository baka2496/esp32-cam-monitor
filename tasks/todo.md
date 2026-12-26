# ESP-32-CAM_remote_monitor todo
最後更新：2026-12-24

## 現況（交接）
- ESP32-CAM（AI-Thinker／OV2640 + PSRAM）韌體：Telegram Bot + 區網 MCP（9 工具；第 9 個 `live_view_link`）+ 板端 TFLite Micro `person_detection`（96×96 灰階 int8）。無雲端 API。指令、工具與設定參數見 README。
- 建置：**必須** `espressif32@6.12.0`（Arduino 2.x；54.x 會讓 TFLite 編譯失敗）、`huge_app.csv`、上傳埠 COM3。驗證：`pio run` → `pio run -t upload` → Serial 115200 見 `Local person_detection ready`。
- 2026-10-17 八工具版全數驗證通過（build、WSL host checks、官方 MCP SDK 2.3.0、COM3 燒錄、實機 8 工具、UXGA 拍照、Telegram 送圖、兩次重開機 NVS 恢復）。證據在 `.pio/parity-*.log`、`.pio/device-check/`（私有，不提交）。
- 2026-12-05 隱蔽夜間版（分支 `feat/night-live-stream`）：開機強制關 GPIO4 閃光燈／GPIO33 紅燈；`/night`／`/day` 預設；增益上限到 128x、`manual_exposure` 0～1200；port 81 MJPEG 即時影片（`STREAM_TOKEN` ≥16、同子網、單一觀看者、觀看時暫停排程與 AI）；NVS 設定 v2（可讀 v1）。host checks 與 `pio run` 通過，**尚未實機燒錄**。
- 多台命名：依出廠 MAC 產生 `esp32cam-<MAC 12 碼>.local`（本機 COM3 板 `esp32cam-a4f00f75bbe0`）；`DEVICE_NAME` 選填顯示名；舊 `esp32cam.local` 會被 403。

## 架構
```
/photo, /monitor_*  → capturePhoto(JPEG，需要時才切 format) → Telegram
/ai_*               → captureGray96（可停留灰階）→ TFLite Invoke
                    → 達標且 cooldown 未擋 → VGA JPEG 警報
Telegram / POST /mcp → 認證與驗證 → device_control → 相機／偵測／排程／NVS／結果／health
```
| 檔案 | 說明 |
|------|------|
| `src/main.cpp` | setup/loop、互斥重型任務、cooldown |
| `src/scheduler.*` | due + markRunning/Done |
| `src/camera.*` | JPEG／灰階 lazy 切換、init 連敗重啟 |
| `src/ai_monitor.*` | TFLite init + 推論 |
| `src/gray_image.*` | 模型輸入的轉正與暗畫面拉亮（純運算，host checks 直接測） |
| `src/telegram.*` / `src/mcp_server.*` | Bot 指令；有界 HTTP、JSON-RPC、分段 base64 圖片 |
| `src/device_control.*` | 兩入口共用設定、NVS 單一版本化 blob、操作、結果、health |
| `src/stream_logic.*` / `src/stream_server.*` | 即時影片：密碼／子網／單一觀看者邏輯；esp_http_server port 81 |
| `src/device_identity.*` | MAC → hostname、顯示名稱 |
| `src/config.h` | secrets + 預設門檻（gitignore，不提交） |
| `test/run_host_checks.py` / `test/check_mcp_sdk.py` | 真實 C++ + 硬體替身、官方 MCP SDK 檢查 |

## 關鍵決策（仍有效）
- 人物判定：`person > no_person + 0.20` **且** `person >= 0.70`，排程警報需連續 2 張；monitor／AI 預設各 10 秒（範圍 3～86400），警報冷卻預設 0；可由 Telegram／MCP 改並存 NVS。
- 排程做完再計時；同 loop 只跑一個重型任務，AI 優先於 monitor。MCP 與 Telegram 串行，兩入口共用 3 秒操作間隔。
- 相機 lazy format；曝光／增益／白平衡自動，曝光補償 +1（COM3 暗場實拍：0 約 78/255、+1 約 144/255），增益上限 16x，JPEG quality=8。
- 切換後以 ROM decoder 1/8 縮圖 RGB 平均等待亮度與色偏收斂（至少 2 秒、最多約 10 秒）；固定等待無效（2／4 秒仍偏暗）。
- PSRAM JPEG 緩衝依 UXGA 配置；一般拍 SVGA，無 PSRAM 降 CIF。
- 立即偵測只回結果不發警報；排程警報送成功才起算冷卻，失敗 30 秒後重試。結果與 health 只保留到重開機。
- MCP：`MCP_AUTH_TOKEN` ≥ 32 字元才啟用；同子網、Host／Origin 白名單、header/body 各 2048 bytes、讀取 1500ms。

## 待辦
- 2026-12-05 Hermes 共用 Bot：`TELEGRAM_COMMANDS 0` = 只發送不收訊息（不呼叫 getUpdates），指令改由 Hermes 透過 MCP；host check `Hermes mode` 防回歸（拿掉保護即失敗）。
- 2026-12-08 實機（COM4，`esp32cam-6809472d6c60`，192.168.1.116）：開機通知、Hermes 拍照／即時影片連結／夜間模式皆通過。影片改用獨立壓縮等級 15，並修好 WiFi 連線後再關省電（`esp_wifi_set_ps(WIFI_PS_NONE)`）、串流合併單一 chunk + `TCP_NODELAY`、切進串流丟棄舊畫質幀。實機拆解耗時確認板子取像僅 65ms，瓶頸在網路傳送（當時電腦→路由器 ping 885～1005ms，吞吐由 5.7KB/s 升至 9.6KB/s），且夜間 128x 增益畫面出現紅綠水平條紋讓單張膨脹至 46KB（正常乾淨畫面約 8～12KB）。
- 2026-12-13 電腦端影片分享（一份板子影片分給觀看者／YOLO／錄影）＋ YOLO 人物通知開關（Hermes MCP `127.0.0.1:8183`）。實測板子 Wi‑Fi -77 dBm、每秒 1～12 張，瓶頸在 Wi‑Fi。
- 2026-12-14 PR #16 已移除沒在用的 YOLO 人物通知與錄影工具；2026-12-23 README、架構圖與 GitHub 簡介同步拿掉，`test/test_readme.py` 會擋下 README 提到不存在的檔案。
- 2026-12-23 照片轉正＋誤報修正（分支 `fix/upright-photo-false-alarm`）已燒到 COM4 板並實測：同畫面轉正前後逐區顏色差 1.6／255（紅藍對調會是 7.6），VGA 轉正 0.9 秒、HD 2.7 秒、UXGA 改拍 XGA 2.3 秒；空場景 46 次最高 0.617、手動曝光壓到 1～4 模擬暗房 18 次最高 0.578，皆未達 0.70。起因：暗處單張誤判 person=0.75，照片側躺。
- 2026-12-23 實測時抓到鏡頭當住：拍照與偵測切換時偶爾 `Camera probe failed 0x105`，舊流程會無限重開也救不回（驅動只斷電 10 ms）。改為斷電 3 秒當場重試，再失敗就保持斷電到下次。實機看過斷電約 4 秒與 10 秒都能恢復；加上當場重試後連續切換 45 次未再發生，當時「當場重試」只有 host check 驗過；2026-12-24 實機序列埠抓到一次 0x105，斷電重試後照片照常送達，已實證有效。根因未確認（疑延長排線或供電）。
- 2026-12-23 真人站在鏡頭前沒收到通知，查出兩個原因：(1) 相機設定幾乎最暗（亮度 -1、曝光 -2、增益 2x），現場照片平均亮度 15／255；試調亮度 0、對比 0、曝光 +1、增益 128x 後約 90，空房間分數 0.21～0.36；已依使用者要求改回原設定，未經同意不要再調。(2) Wi-Fi -85 dBm 時照片傳不完：舊程式限 10 秒內傳完，17 KB 成功、58 KB 失敗。改為「10 秒沒進展才放棄、最多 60 秒、沒送達再試一次」，傳送時關閉 Wi-Fi 省電，文字通知等回應 1.5→5 秒。
- 2026-12-23 上述大張照片測試途中板子離線，之後沒有重開就自行恢復連線（離線多久與原因未確認，當時沒接序列埠）。已加：離線滿 5 分鐘重開、主迴圈卡住 300 秒由看門狗重開。
- 2026-12-24 傳送修正已燒到板子（COM4），設定未變：-82～-86 dBm 下 vga／hd／uxga 共 5 張（10～28 KB）全部送達 Telegram，每張含拍照轉正約 17～28 秒；即時影片每秒 16 張、壞影格 0；無 brownout、無當機。58 KB 的大照片未重現（現在畫面細節少，檔案較小）。
- 2026-12-26 20:45～20:57 暗房只有一道光，6 次誤報（0.70～0.76）；12-27 開燈時掛著的衣褲也被判成人（4 次中 2 次過 0.70）。分支 `fix/false-person-alerts`：太暗不判斷、畫面沒變不通知。電腦端用 6 張誤報照片驗證全數擋下。
- [ ] 燒錄 `fix/false-person-alerts`：從序列埠看板子實際的明暗範圍與變動格數，確認門檻（32／3 格）夠寬，再觀察數分鐘無誤報。人形偵測維持關閉（使用者 12-26 要求）。
- [ ] 在原安裝位置確認：真人站在鏡頭前會通知、細節多的大照片（約 58 KB）也送得到、觀察數晚有無誤報與離線。
- [ ] 實機燒錄夜間版：確認全程無燈、`/night` 暗處畫質、`/live` 手機觀看、延長排線穩定度。
- [ ] 燒錄後用 `hermes mcp add esp32cam --url http://<IP>/mcp --auth header` 接上 Hermes，並在 Telegram 實測。
- [ ] 從真人 Telegram 帳號逐條送入所有新指令（目前以真實 router + Bot 替身驗證）。
- [ ] 實測真人進出辨識準度、戶外與明暗切換環境光線。

## 已知問題／刻意不處理
- TinyML 準度有限（遠距／暗處／雜物易誤判）；警報 JPEG ≠ 模型輸入幀；固定對焦。
- `setInsecure()` 不驗 TLS 憑證（家用簡化）；MCP 為區網預共享金鑰 HTTP，未加密、無 OAuth，勿轉發上網。
- monitor + AI 皆短間隔時仍會忙碌，同步工作會讓其他請求等待。
- 2026-12-14 曾出現一次鏡頭整面彩色橫條紋（照片與影片都是），軟重開即恢復；連續切換尺寸 30 次、自動模式 6 分鐘都未重現，原因未確認（疑長時間高負載或發熱）。
- 2026-12-14 下午「整面彩色雜訊」查明是房間太暗（最大曝光全黑、無 brownout、無重開；XCLK 10 MHz 實測更糟）。已加壞影格丟棄重抓。上面那次條紋若再出現，先看序列埠 `bad frames dropped` 與房間亮度。
