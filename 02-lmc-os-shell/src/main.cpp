#include <M5Cardputer.h>
#include <ArduinoJson.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <WebServer.h>
#include <SD.h>
#include <SPI.h>
#include <Update.h>
#include <esp_now.h>
#include <vector>
#include <math.h>
#include <lgfx/v1/panel/Panel_ILI9342.hpp>

// Cardputer-Adv shared SPI3 (HSPI) pins for SD + EXT 14-pin TFT
static constexpr int SD_CS   = 12;
static constexpr int SPI_SCK = 40;
static constexpr int SPI_MISO= 39;
static constexpr int SPI_MOSI= 14;

static SPIClass g_extSpi(HSPI);

// External 14-pin SPI TFT (ILI9341/ILI9342 on Cardputer-Adv EXT 2.54-14P)
class LGFX_External : public lgfx::LGFX_Device {
  lgfx::Panel_ILI9342 _extPanel;
  lgfx::Bus_SPI _extBus;
public:
  LGFX_External() {
    auto b = _extBus.config();
    b.spi_host = SPI3_HOST;
    b.spi_mode = 0;
    b.freq_write = 27000000;
    b.freq_read = 16000000;
    b.spi_3wire = false;
    b.use_lock = true;
    b.dma_channel = SPI_DMA_CH_AUTO;
    b.pin_sclk = SPI_SCK;
    b.pin_mosi = SPI_MOSI;
    b.pin_miso = SPI_MISO;
    b.pin_dc   = 6;
    _extBus.config(b);
    _extPanel.setBus(&_extBus);

    auto p = _extPanel.config();
    p.pin_cs = 5;
    p.pin_rst = 3;
    p.pin_busy = -1;
    p.panel_width = 320;
    p.panel_height = 240;
    p.offset_x = 0;
    p.offset_y = 0;
    p.offset_rotation = 0;
    p.readable = false;
    p.invert = false;
    p.rgb_order = false;
    p.dlen_16bit = false;
    p.bus_shared = true;
    _extPanel.config(p);
    setPanel(&_extPanel);
  }
  void setRgbOrder(bool rgb) {
    auto p = _extPanel.config();
    p.rgb_order = rgb;
    _extPanel.config(p);
  }
};

static LGFX_External g_extDisp;
static M5Canvas* g_canvas = nullptr;     // 240x135 small screen (Launcher + Setting Bars)
static M5Canvas* g_extCanvas = nullptr;  // 320x240 big screen (Active APP Output)
static WebServer g_web(80);
static WiFiUDP g_udp;
static Preferences g_prefs;
static constexpr uint16_t TELEM_UDP_PORT = 19888;
static String g_rxSource = "IDLE";
static bool g_udpStarted = false;
static unsigned long g_lastUsbMs = 0;
static unsigned long g_lastWifiMs = 0;

struct TelemetryState {
  String lmcState = "WAIT";
  String model = "waiting USB...";
  int port8080 = 0, port8085 = 0, port8115 = 0, port3210 = 0, port3220 = 0;
  float gpu0UsedGb = 0.0f, gpu0TotalGb = 20.0f; int gpu0Temp = 0;
  float gpu1UsedGb = 0.0f, gpu1TotalGb = 20.0f; int gpu1Temp = 0;
  String vivianGear = "unknown";
  float tps = 0.0f;
  float cpu = 0.0f, ramu = 0.0f, ramt = 64.0f;
  int dskc = 0, dskj = 0;
  String fwip = "", fwmd5 = "";
  unsigned long lastRxMs = 0;
};

static TelemetryState g_state;
static int  g_app = 0;        // 0:LMC, 1:WIN, 2:SD, 3:WUI, 4:OTA, 5:WIFI, 6:PC MIC, 7:DEMO, 8:SYS
static constexpr int APP_COUNT = 9;
static bool g_inApp = false;  // false = Level 1 Icon Dock, true = Level 2 Horizontal Bars
static int  g_barIdx = 0;     // Selected horizontal bar inside active APP
static int  g_batPct = 100;
static bool g_batChg = false;
static unsigned long g_lastBatMs = 0;
static int  g_themeIdx = 0;   // 0:AMBER, 1:TARS CYAN, 2:GREEN, 3:ICE BLUE, 4:MAGENTA, 5:CUSTOM
static int  g_customHue = 0;  // 0..11 custom vivid RGB565 presets
static uint8_t g_extRot = 0;  // Auto-verified landscape in setup()
static bool g_extInvert = true;
static bool g_extRgb = false;
static String g_rxBuf;

// Silky Astra / LUMEN Spring Physics State (Small + Big Screen)
static float g_dockX = 8.0f;
static float g_dockScroll = 0.0f;
static float g_barSelY = 24.0f;
static float g_barScroll = 0.0f;
static float g_smallOffsetX = 0.0f;
static float g_extOffsetX = 0.0f;
static float g_extSelY = 84.0f;
static float g_dispGpu0 = 0.0f, g_dispGpu1 = 0.0f, g_dispTps = 0.0f;
static float g_dispCpu = 0.0f, g_dispRam = 0.0f;
static bool  g_extDirty = true;

// Real Telemetry History
static const int HIST_N = 28;
static float g_tpsHist[HIST_N]  = {0};
static float g_gpu0Hist[HIST_N] = {0};
static float g_gpu1Hist[HIST_N] = {0};
static float g_cpuHist[HIST_N]  = {0};
static float g_ramHist[HIST_N]  = {0};

// SD Launcher state
struct SdEntry { String name; bool isDir; size_t size; };
static bool g_sdReady = false;
static String g_cwd = "/";
static std::vector<SdEntry> g_entries;
static String g_sysMsg = "READY";

// WUI & WiFi Interactive state
static bool g_wuiOn = false;
static String g_wifiIp = "OFF";
static std::vector<String> g_ssids;
static bool g_typingPass = false;
static String g_passInput;
static String g_targetSsid;
static File g_uploadFile;

// DEMO Toolkit state (Factory Demo Tools: Scan / Mic / ESP-NOW Chat / Key Matrix)
struct DemoScanItem { String ssid; int32_t rssi; uint8_t ch; bool open; };
static int g_demoMode = 0; // 0:SCAN, 1:MIC, 2:CHAT, 3:KEYS
static bool g_demoFull = false; // false = Level 2 Sub-Icon Menu, true = Fullscreen Sub-App
static float g_demoDockX = 13.0f;
static int g_demoScanScroll = 0;
static const char* DEMO_MODES[4] = {"SCAN", "MIC", "CHAT", "KEYS"};
static std::vector<DemoScanItem> g_demoScans;
static volatile bool g_micActive = false;
static bool g_micMuted = false;
static bool g_micBg = false;
static float g_micGain = 1.5f;
static WiFiUDP g_micUdp;
static constexpr uint16_t MIC_UDP_PORT = 19890;
static uint32_t g_micTxPkts = 0;
static uint32_t g_micPktRate = 0;
static unsigned long g_micPktWinMs = 0;
static volatile int g_micSampleRate = 24000;
static volatile int g_micPendingRate = 0;
static constexpr int MIC_MAX_SAMPLES = 384;
static int16_t g_micPingPong[2][MIC_MAX_SAMPLES];
static TaskHandle_t g_micTaskHandle = nullptr;
static volatile bool g_micUiDirty = false;
static float g_micBars[24] = {0};
static float g_micRms = 0.0f;
static unsigned long g_lastMicMs = 0;
static bool g_espNowReady = false;
static bool g_typingChat = false;
static String g_chatInput;
static std::vector<String> g_chatLog;
static uint32_t g_chatSeq = 0;
static String g_lastKeyInfo = "NONE";
static bool g_modFn = false, g_modCtrl = false, g_modOpt = false, g_modAlt = false, g_modShift = false;

// VFD Phosphor Glow Palette (True 16-bit RGB565 VFD Tube Colors) + Special Semantic Colors
static const uint16_t CUSTOM_HUES[12] = {
  0x07FA, 0x07FF, 0x3EFF, 0x07EF, 0x7FE0, 0xFFE0,
  0xFCE0, 0xFB40, 0xF9CB, 0xF818, 0x83FF, 0xDFFF
};
static const char* THEME_NAMES[6] = {
  "VFD CYAN", "VFD AMBER", "VFD EMERALD", "VFD ICE", "VFD CORAL", "CUSTOM"
};

static uint16_t cBg()     { return 0x0000; }
static uint16_t cCard()   { return 0x0000; }
static uint16_t cPanel()  { return 0x0000; }
static uint16_t cMain()   {
  switch (g_themeIdx) {
    case 0: return 0x07FA; // Classic VFD Tube Cyan-Mint (#00FFD0)
    case 1: return 0xFCE0; // VFD Warm Amber (#FF9E00)
    case 2: return 0x07EF; // VFD Phosphor Emerald (#00FF7A)
    case 3: return 0x3EFF; // VFD Ice Blue (#38DCFF)
    case 4: return 0xF9CB; // VFD Coral Red (#FF3858)
    default: return CUSTOM_HUES[g_customHue % 12];
  }
}
static uint16_t cBorder() { return cMain(); }
static uint16_t cText()   { return cMain(); }
static uint16_t cPeak()   { return cMain(); }
static uint16_t cDim()    { return cMain(); }
static uint16_t cOk()     { return 0x07E0; } // Special: Live/ON green
static uint16_t cWarn()   { return 0xF800; } // Special: High temp / error red

// High-Contrast Big-Pixel Helpers (Strata Reference Style)
static void pxPlot(LovyanGFX& d, int gx, int gy, int sz, uint16_t col) {
  d.fillRect(gx, gy, sz, sz, col);
}

static void pxLine(LovyanGFX& d, int x0, int y0, int x1, int y1, int sz, uint16_t col) {
  int steps = max(abs(x1 - x0), abs(y1 - y0)) / max(1, sz);
  if (steps <= 0) { pxPlot(d, x0, y0, sz, col); return; }
  for (int i = 0; i <= steps; i++) {
    int x = x0 + ((x1 - x0) * i) / steps;
    int y = y0 + ((y1 - y0) * i) / steps;
    x = (x / sz) * sz;
    y = (y / sz) * sz;
    d.fillRect(x, y, sz, sz, col);
  }
}

static void pxRect(LovyanGFX& d, int x, int y, int w, int h, int sz, uint16_t col) {
  d.fillRect(x, y, w, sz, col);
  d.fillRect(x, y + h - sz, w, sz, col);
  d.fillRect(x, y, sz, h, col);
  d.fillRect(x + w - sz, y, sz, h, col);
}
static inline float springStep(float cur, float target, float k = 0.28f) {
  float d = target - cur;
  return (fabsf(d) < 0.2f) ? target : (cur + d * k);
}

static void drawLumenCard(LovyanGFX& d, int x, int y, int w, int h, int r = 5) {
  d.fillRoundRect(x, y, w, h, r, 0x0000);
  d.drawRoundRect(x, y, w, h, r, cBorder());
}

static void drawSegmentedBar(LovyanGFX& d, int x, int y, int w, int h, float ratio) {
  ratio = max(0.0f, min(1.0f, ratio));
  d.drawFastVLine(x, y, h, cMain());
  const int segs = 18;
  const int gap = 2;
  int sw = max(2, (w - 4 - (segs - 1) * gap) / segs);
  int lit = (int)roundf(ratio * segs);
  for (int i = 0; i < segs; i++) {
    int sx = x + 3 + i * (sw + gap);
    if (sx + sw > x + w - 2) break;
    if (i < lit) d.fillRect(sx, y + 1, sw, h - 2, (i >= segs - 2) ? cWarn() : cMain());
  }
}

static void drawMcuSpark(LovyanGFX& d, int x, int y, int w, int h, const float* vals, float maxVal) {
  d.fillRect(x, y, w, h, 0x0000);
  d.drawFastVLine(x, y, h, cMain());
  d.drawFastHLine(x, y + h - 1, w, cMain());
  float peak = max(1.0f, maxVal);
  for (int i = 0; i < HIST_N; i++) if (vals[i] > peak) peak = vals[i];
  int prevX = x + 2, prevY = y + h - 3;
  for (int i = 0; i < HIST_N; i++) {
    int px = x + 2 + (i * (w - 5)) / (HIST_N - 1);
    float r = max(0.0f, min(1.0f, vals[i] / peak));
    int py = y + h - 3 - (int)(r * (h - 6));
    if (i > 0) d.drawLine(prevX, prevY, px, py, cMain());
    prevX = px; prevY = py;
  }
}

static void scanSdDir() {
  g_entries.clear();
  if (!g_sdReady) g_sdReady = SD.begin(SD_CS, g_extSpi, 20000000);
  if (!g_sdReady) { g_sysMsg = "NO SD CARD"; g_extDirty = true; return; }
  if (g_cwd != "/") g_entries.push_back({"..", true, 0});
  File dir = SD.open(g_cwd);
  if (!dir) { g_sysMsg = "DIR ERR"; g_extDirty = true; return; }
  while (File f = dir.openNextFile()) {
    String nm = String(f.name());
    int sl = nm.lastIndexOf('/');
    if (sl >= 0) nm = nm.substring(sl + 1);
    if (!nm.startsWith(".")) g_entries.push_back({nm, f.isDirectory(), f.size()});
    f.close();
  }
  dir.close();
  if (g_inApp && g_app == 2 && g_barIdx >= (int)g_entries.size()) g_barIdx = max(0, (int)g_entries.size() - 1);
  g_sysMsg = g_cwd + " (" + String(g_entries.size()) + ")";
  g_extDirty = true;
}

static String fullPathFor(const String& name) {
  return (g_cwd == "/") ? ("/" + name) : (g_cwd + "/" + name);
}

static void flashBinFromSd(const String& path) {
  if (!g_sdReady) return;
  File f = SD.open(path, FILE_READ);
  if (!f) { g_sysMsg = "OPEN FAIL"; g_extDirty = true; return; }
  size_t len = f.size();
  g_sysMsg = "FLASHING...";
  if (!Update.begin(len, U_FLASH)) { f.close(); g_sysMsg = "OTA FAIL"; g_extDirty = true; return; }
  uint8_t buf[1024];
  while (f.available()) {
    size_t n = f.read(buf, sizeof(buf));
    if (Update.write(buf, n) != n) { f.close(); Update.abort(); g_sysMsg = "WRITE FAIL"; g_extDirty = true; return; }
  }
  f.close();
  if (Update.end(true)) { g_sysMsg = "OK REBOOT"; delay(300); ESP.restart(); }
  else { g_sysMsg = "END FAIL"; g_extDirty = true; }
}

static void scanWifiNetworks() {
  g_ssids.clear();
  WiFi.mode(WIFI_AP_STA);
  int n = WiFi.scanNetworks();
  for (int i = 0; i < min(n, 10); i++) {
    String s = WiFi.SSID(i);
    if (s.length() > 0) g_ssids.push_back(s);
  }
  g_sysMsg = "WIFI:" + String(g_ssids.size());
  g_extDirty = true;
}

static void startWuiWithWifi(const String& ssid, const String& pass) {
  if (ssid.length() > 0) {
    g_prefs.begin("lmc_os", false);
    g_prefs.putString("ssid", ssid);
    g_prefs.putString("pass", pass);
    g_prefs.end();
    WiFi.mode(WIFI_AP_STA);
    WiFi.begin(ssid.c_str(), pass.c_str());
    unsigned long t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < 8000) delay(150);
  } else {
    WiFi.mode(WIFI_AP);
  }
  WiFi.softAP("LMC-Cardputer", "12345678");
  g_wifiIp = (WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString() : WiFi.softAPIP().toString();
  g_udp.begin(TELEM_UDP_PORT);

  g_web.on("/", HTTP_GET, []() {
    String rows = "";
    if (g_sdReady) {
      File root = SD.open("/");
      while (File f = root.openNextFile()) {
        String nm = String(f.name());
        if (!nm.startsWith("/")) nm = "/" + nm;
        rows += "<li>" + nm + " (" + String(f.size() / 1024) + " KB) "
                "<a style='color:#f55' href='/del?p=" + nm + "'>[DEL]</a></li>";
        f.close();
      }
      root.close();
    }
    String html = "<html><body style='background:#000;color:#fa0;font-family:monospace'>"
                  "<h2>[// LMC-OS WUI LAUNCHER]</h2>"
                  "<p>IP: " + g_wifiIp + " | SD: " + g_sysMsg + "</p>"
                  "<h3>1. Upload File to SD /</h3>"
                  "<form method='POST' action='/upload' enctype='multipart/form-data'>"
                  "<input type='file' name='f'><button type='submit'>Upload SD</button></form>"
                  "<h3>2. WebOTA Flash Firmware (.bin)</h3>"
                  "<form method='POST' action='/ota' enctype='multipart/form-data'>"
                  "<input type='file' name='fw'><button type='submit'>Flash OTA</button></form>"
                  "<h3>3. SD Root Files</h3><ul>" + rows + "</ul></body></html>";
    g_web.send(200, "text/html", html);
  });
  g_web.on("/del", HTTP_GET, []() {
    String p = g_web.arg("p");
    if (g_sdReady && p.length() > 1) SD.remove(p);
    scanSdDir();
    g_web.sendHeader("Location", "/");
    g_web.send(302, "text/plain", "");
  });
  g_web.on("/ota", HTTP_POST,
    []() { g_web.send(200, "text/plain", Update.hasError() ? "OTA FAIL" : "OTA OK REBOOTING"); delay(400); ESP.restart(); },
    []() {
      HTTPUpload& up = g_web.upload();
      if (up.status == UPLOAD_FILE_START) Update.begin(UPDATE_SIZE_UNKNOWN);
      else if (up.status == UPLOAD_FILE_WRITE) Update.write(up.buf, up.currentSize);
      else if (up.status == UPLOAD_FILE_END) Update.end(true);
    }
  );
  g_web.on("/upload", HTTP_POST,
    []() { g_web.send(200, "text/plain", "OK"); scanSdDir(); },
    []() {
      HTTPUpload& up = g_web.upload();
      if (up.status == UPLOAD_FILE_START && g_sdReady) {
        g_uploadFile = SD.open("/" + up.filename, FILE_WRITE);
      } else if (up.status == UPLOAD_FILE_WRITE && g_uploadFile) {
        g_uploadFile.write(up.buf, up.currentSize);
      } else if (up.status == UPLOAD_FILE_END && g_uploadFile) {
        g_uploadFile.close();
      }
    }
  );
  g_web.begin();
  g_wuiOn = true;
  g_sysMsg = "WUI:" + g_wifiIp;
  g_extDirty = true;
}

static void stopWui() {
  g_web.stop();
  WiFi.softAPdisconnect(true);
  WiFi.disconnect(true);
  g_wuiOn = false;
  g_wifiIp = "OFF";
  g_sysMsg = "WUI OFF";
  g_extDirty = true;
}

// Original 2px Geometric Icons (TARS / GreyZone Crisp-Stroke + Negative-Space Style)
static void drawAppIcon(LovyanGFX& d, int idx, int cx, int cy, uint16_t fg, uint16_t dim, uint16_t bg, int sz = 1) {
  int ox = cx - 12 * sz;
  int oy = cy - 12 * sz;
  if (idx == 0) { // 01 LMC MON: 2px L-Brackets + 2px Core Signal Pillars
    d.fillRect(ox + 2*sz, oy + 3*sz, 6*sz, 2*sz, fg); d.fillRect(ox + 2*sz, oy + 3*sz, 2*sz, 6*sz, fg);
    d.fillRect(ox + 16*sz, oy + 3*sz, 6*sz, 2*sz, fg); d.fillRect(ox + 20*sz, oy + 3*sz, 2*sz, 6*sz, fg);
    d.fillRect(ox + 2*sz, oy + 19*sz, 6*sz, 2*sz, fg); d.fillRect(ox + 2*sz, oy + 15*sz, 2*sz, 6*sz, fg);
    d.fillRect(ox + 16*sz, oy + 19*sz, 6*sz, 2*sz, fg); d.fillRect(ox + 20*sz, oy + 15*sz, 2*sz, 6*sz, fg);
    d.fillRect(ox + 7*sz, oy + 8*sz, 2*sz, 9*sz, fg);
    d.fillRect(ox + 11*sz, oy + 11*sz, 2*sz, 6*sz, fg);
    d.fillRect(ox + 15*sz, oy + 7*sz, 2*sz, 10*sz, fg);
  } else if (idx == 1) { // 02 WIN RES: 2px 4-Quadrant Matrix Frame + Crossbars
    d.fillRect(ox + 3*sz, oy + 3*sz, 18*sz, 18*sz, fg);
    d.fillRect(ox + 5*sz, oy + 5*sz, 14*sz, 14*sz, bg);
    d.fillRect(ox + 11*sz, oy + 3*sz, 2*sz, 18*sz, fg);
    d.fillRect(ox + 3*sz, oy + 11*sz, 18*sz, 2*sz, fg);
    d.fillRect(ox + 7*sz, oy + 7*sz, 2*sz, 2*sz, fg);
    d.fillRect(ox + 15*sz, oy + 15*sz, 2*sz, 2*sz, fg);
  } else if (idx == 2) { // 03 SD BOOT: 2px Chamfered Flash Cartridge + Pin Ticks + Core
    d.fillRect(ox + 4*sz, oy + 2*sz, 12*sz, 2*sz, fg);
    d.fillRect(ox + 4*sz, oy + 2*sz, 2*sz, 19*sz, fg);
    d.fillRect(ox + 4*sz, oy + 19*sz, 16*sz, 2*sz, fg);
    d.fillRect(ox + 18*sz, oy + 6*sz, 2*sz, 15*sz, fg);
    d.fillTriangle(ox + 15*sz, oy + 2*sz, ox + 19*sz, oy + 6*sz, ox + 17*sz, oy + 6*sz, fg);
    d.fillTriangle(ox + 15*sz, oy + 2*sz, ox + 15*sz, oy + 4*sz, ox + 17*sz, oy + 6*sz, fg);
    d.fillRect(ox + 8*sz, oy + 5*sz, 2*sz, 3*sz, fg);
    d.fillRect(ox + 12*sz, oy + 5*sz, 2*sz, 3*sz, fg);
    d.fillRect(ox + 9*sz, oy + 12*sz, 6*sz, 4*sz, fg);
  } else if (idx == 3) { // 04 WEB WUI: 2px Browser Window + 2px Up-Transfer Arrow
    d.fillRect(ox + 2*sz, oy + 4*sz, 20*sz, 16*sz, fg);
    d.fillRect(ox + 4*sz, oy + 8*sz, 16*sz, 10*sz, bg);
    d.fillRect(ox + 4*sz, oy + 5*sz, 2*sz, 2*sz, bg);
    d.fillRect(ox + 7*sz, oy + 5*sz, 2*sz, 2*sz, bg);
    d.fillTriangle(cx, oy + 9*sz, cx - 4*sz, oy + 13*sz, cx + 4*sz, oy + 13*sz, fg);
    d.fillRect(cx - 1*sz, oy + 13*sz, 2*sz, 4*sz, fg);
  } else if (idx == 4) { // 05 OTA UPD: 2px Ring + 2px Down-Sync Arrow
    d.fillCircle(cx, cy, 9*sz, fg);
    d.fillCircle(cx, cy, 7*sz, bg);
    d.fillRect(cx - 1*sz, oy + 5*sz, 2*sz, 8*sz, fg);
    d.fillTriangle(cx, cy + 4*sz, cx - 4*sz, cy, cx + 4*sz, cy, fg);
  } else if (idx == 5) { // 06 WIFI NET: 3x3 Core + 2px Stepped Geometric Wings
    d.fillRect(cx - 1*sz, cy - 1*sz, 3*sz, 3*sz, fg);
    d.fillRect(ox + 6*sz, oy + 7*sz, 2*sz, 10*sz, fg);
    d.fillRect(ox + 16*sz, oy + 7*sz, 2*sz, 10*sz, fg);
    d.fillRect(ox + 2*sz, oy + 4*sz, 2*sz, 16*sz, fg);
    d.fillRect(ox + 20*sz, oy + 4*sz, 2*sz, 16*sz, fg);
    d.fillRect(ox + 2*sz, oy + 4*sz, 4*sz, 2*sz, fg); d.fillRect(ox + 2*sz, oy + 18*sz, 4*sz, 2*sz, fg);
    d.fillRect(ox + 18*sz, oy + 4*sz, 4*sz, 2*sz, fg); d.fillRect(ox + 18*sz, oy + 18*sz, 4*sz, 2*sz, fg);
  } else if (idx == 6) { // 07 PC MIC: 2px Mic Capsule + Stand
    d.fillRect(cx - 3*sz, oy + 3*sz, 6*sz, 10*sz, fg);
    d.fillRect(cx - 1*sz, oy + 5*sz, 2*sz, 6*sz, bg);
    d.fillRect(cx - 5*sz, oy + 10*sz, 2*sz, 4*sz, fg);
    d.fillRect(cx + 3*sz, oy + 10*sz, 2*sz, 4*sz, fg);
    d.fillRect(cx - 4*sz, oy + 14*sz, 8*sz, 2*sz, fg);
    d.fillRect(cx - 1*sz, oy + 16*sz, 2*sz, 3*sz, fg);
    d.fillRect(cx - 4*sz, oy + 19*sz, 8*sz, 2*sz, fg);
  } else if (idx == 7) { // 08 DEMO: 2px Scope Frame + Stepped Audio/Signal Waveform
    d.fillRect(ox + 2*sz, oy + 4*sz, 20*sz, 16*sz, fg);
    d.fillRect(ox + 4*sz, oy + 6*sz, 16*sz, 12*sz, bg);
    d.fillRect(ox + 6*sz, oy + 11*sz, 2*sz, 2*sz, fg);
    d.fillRect(ox + 8*sz, oy + 8*sz, 2*sz, 8*sz, fg);
    d.fillRect(ox + 10*sz, oy + 10*sz, 2*sz, 4*sz, fg);
    d.fillRect(ox + 12*sz, oy + 7*sz, 2*sz, 10*sz, fg);
    d.fillRect(ox + 14*sz, oy + 9*sz, 2*sz, 6*sz, fg);
    d.fillRect(ox + 16*sz, oy + 11*sz, 2*sz, 2*sz, fg);
  } else { // 09 SYS CFG: 2px Industrial Gear + Bore
    d.fillCircle(cx, cy, 6*sz, fg);
    d.fillRect(cx - 1*sz, cy - 10*sz, 2*sz, 20*sz, fg);
    d.fillRect(cx - 10*sz, cy - 1*sz, 20*sz, 2*sz, fg);
    d.fillRect(cx - 7*sz, cy - 7*sz, 3*sz, 3*sz, fg);
    d.fillRect(cx + 4*sz, cy - 7*sz, 3*sz, 3*sz, fg);
    d.fillRect(cx - 7*sz, cy + 4*sz, 3*sz, 3*sz, fg);
    d.fillRect(cx + 4*sz, cy + 4*sz, 3*sz, 3*sz, fg);
    d.fillCircle(cx, cy, 3*sz, bg);
  }
}

static void micStreamTask(void* arg) {
  (void)arg;
  int bufIdx = 0;
  int sr = g_micSampleRate;
  int fs = (sr == 24000) ? 384 : 256;
  M5Cardputer.Mic.record(g_micPingPong[0], fs, sr);
  M5Cardputer.Mic.record(g_micPingPong[1], fs, sr);
  uint8_t pkt[4 + MIC_MAX_SAMPLES * 2];
  pkt[0] = 'M'; pkt[1] = 'I'; pkt[2] = 'C'; pkt[3] = (sr == 24000) ? '2' : '1';
  IPAddress hostIp;
  unsigned long lastAckMs = 0;
  while (g_micActive) {
    int rp = g_micUdp.parsePacket();
    if (rp >= 4) {
      uint8_t ack[16];
      int n = g_micUdp.read(ack, sizeof(ack));
      if (n >= 4 && ack[0] == 'M' && (ack[1] == 'A' || ack[1] == 'H')) {
        hostIp = g_micUdp.remoteIP();
        lastAckMs = millis();
      } else if (n >= 6 && memcmp(ack, "RATE16", 6) == 0) {
        g_micPendingRate = 16000;
      } else if (n >= 6 && memcmp(ack, "RATE24", 6) == 0) {
        g_micPendingRate = 24000;
      }
    }
    uint8_t rec = M5Cardputer.Mic.isRecording();
    if (rec < 2) {
      const int16_t* src = g_micPingPong[bufIdx];
      bool streamOn = (g_app == 6 && g_inApp) || (g_app == 7 && g_demoFull && g_demoMode == 1) || g_micBg;
      if (streamOn && WiFi.status() == WL_CONNECTED && !g_micMuted) {
        IPAddress dest;
        if (hostIp != IPAddress(0, 0, 0, 0) && (millis() - lastAckMs < 10000)) {
          dest = hostIp;
        } else if (!(g_state.fwip.length() >= 7 && dest.fromString(g_state.fwip))) {
          dest = IPAddress(255, 255, 255, 255);
        }
        memcpy(pkt + 4, src, fs * 2);
        if (g_micUdp.beginPacket(dest, MIC_UDP_PORT)) {
          g_micUdp.write(pkt, 4 + fs * 2);
          g_micUdp.endPacket();
          g_micTxPkts++;
        }
      }
      double sumSq = 0.0;
      int step = fs / 24;
      for (int b = 0; b < 24; b++) {
        int s0 = b * step;
        double peak = 0.0;
        for (int k = 0; k < step; k++) {
          double av = g_micMuted ? 0.0 : fabs((double)src[s0 + k]);
          if (av > peak) peak = av;
          sumSq += av * av;
        }
        float norm = (float)min(1.0, (peak * g_micGain) / 3200.0);
        g_micBars[b] = g_micBars[b] * 0.40f + norm * 0.60f;
      }
      g_micRms = (float)sqrt(sumSq / (double)(step * 24));
      unsigned long nowMs = millis();
      if (nowMs - g_micPktWinMs >= 1000) {
        g_micPktRate = g_micTxPkts;
        g_micTxPkts = 0;
        g_micPktWinMs = nowMs;
      }
      g_micUiDirty = true;
      M5Cardputer.Mic.record(g_micPingPong[bufIdx], fs, sr);
      bufIdx ^= 1;
    } else {
      vTaskDelay(pdMS_TO_TICKS(2));
    }
  }
  g_micTaskHandle = nullptr;
  vTaskDelete(nullptr);
}

static void setDemoMic(bool on) {
  if (on && !g_micActive) {
    if (M5Cardputer.Speaker.isEnabled()) M5Cardputer.Speaker.end();
    auto mcfg = M5Cardputer.Mic.config();
    mcfg.sample_rate = g_micSampleRate;
    M5Cardputer.Mic.config(mcfg);
    if (M5Cardputer.Mic.begin()) {
      WiFi.setSleep(false);
      g_micUdp.begin(MIC_UDP_PORT);
      g_micActive = true;
      g_micPktWinMs = millis();
      g_micTxPkts = 0;
      xTaskCreatePinnedToCore(micStreamTask, "mic_tx", 4096, nullptr, 3, &g_micTaskHandle, 0);
    }
  } else if (!on && g_micActive) {
    g_micActive = false;
    uint32_t t0 = millis();
    while (g_micTaskHandle != nullptr && (millis() - t0 < 120)) delay(2);
    t0 = millis();
    while (M5Cardputer.Mic.isRecording() && (millis() - t0 < 80)) delay(1);
    g_micUdp.stop();
    M5Cardputer.Mic.end();
  }
}

static void saveDemoScanToSd() {
  if (!g_sdReady) return;
  if (!SD.exists("/lmc-os")) SD.mkdir("/lmc-os");
  File f = SD.open("/lmc-os/demo_scan.json", FILE_WRITE);
  if (!f) return;
  JsonDocument doc;
  JsonArray arr = doc.to<JsonArray>();
  for (auto& it : g_demoScans) {
    JsonObject o = arr.add<JsonObject>();
    o["s"] = it.ssid; o["r"] = it.rssi; o["c"] = it.ch; o["o"] = it.open;
  }
  serializeJson(doc, f);
  f.close();
}

static void loadDemoScanFromSd() {
  g_demoScans.clear();
  if (!g_sdReady || !SD.exists("/lmc-os/demo_scan.json")) return;
  File f = SD.open("/lmc-os/demo_scan.json", FILE_READ);
  if (!f) return;
  JsonDocument doc;
  if (!deserializeJson(doc, f)) {
    for (JsonObject o : doc.as<JsonArray>()) {
      DemoScanItem it;
      it.ssid = String(o["s"] | "<hidden>");
      it.rssi = o["r"] | -90;
      it.ch = o["c"] | 1;
      it.open = o["o"] | false;
      g_demoScans.push_back(it);
    }
  }
  f.close();
}

static void appendDemoChatToSd(const String& line) {
  if (!g_sdReady) return;
  if (!SD.exists("/lmc-os")) SD.mkdir("/lmc-os");
  File f = SD.open("/lmc-os/demo_chat.txt", FILE_APPEND);
  if (!f) return;
  f.println(line);
  f.close();
}

static void loadDemoChatFromSd() {
  g_chatLog.clear();
  if (!g_sdReady || !SD.exists("/lmc-os/demo_chat.txt")) return;
  File f = SD.open("/lmc-os/demo_chat.txt", FILE_READ);
  if (!f) return;
  while (f.available()) {
    String ln = f.readStringUntil('\n');
    ln.trim();
    if (ln.length() > 0) {
      if (g_chatLog.size() >= 7) g_chatLog.erase(g_chatLog.begin());
      g_chatLog.push_back(ln);
    }
  }
  f.close();
}

static void releaseSingleToolMemory(int appId) {
  if (appId == 2) {
    g_entries.clear();
    g_entries.shrink_to_fit();
  } else if (appId == 5) {
    g_ssids.clear();
    g_ssids.shrink_to_fit();
  } else if (appId == 6) {
    setDemoMic(false);
    memset(g_micPingPong, 0, sizeof(g_micPingPong));
    memset(g_micBars, 0, sizeof(g_micBars));
    g_micRms = 0.0f;
  } else if (appId == 7) {
    if (!g_micBg) setDemoMic(false);
    memset(g_micPingPong, 0, sizeof(g_micPingPong));
    memset(g_micBars, 0, sizeof(g_micBars));
    g_micRms = 0.0f;
    g_demoScans.clear();
    g_demoScans.shrink_to_fit();
    g_chatLog.clear();
    g_chatLog.shrink_to_fit();
    g_chatInput = "";
    g_lastKeyInfo = "NONE";
  }
}

static void runDemoScan() {
  g_demoScans.clear();
  int n = WiFi.scanNetworks(false, true);
  for (int i = 0; i < n && i < 10; i++) {
    DemoScanItem it;
    it.ssid = WiFi.SSID(i);
    if (it.ssid.length() == 0) it.ssid = "<hidden>";
    it.rssi = WiFi.RSSI(i);
    it.ch = (uint8_t)WiFi.channel(i);
    it.open = (WiFi.encryptionType(i) == WIFI_AUTH_OPEN);
    g_demoScans.push_back(it);
  }
  WiFi.scanDelete();
  saveDemoScanToSd();
  g_sysMsg = "SCAN:" + String((int)g_demoScans.size());
  g_extDirty = true;
}

static void onEspNowRecv(const esp_now_recv_info* info, const uint8_t* data, int len) {
  const uint8_t* mac = info->src_addr;
  char buf[64];
  int cp = min(len, 42);
  memcpy(buf, data, cp);
  buf[cp] = '\0';
  char line[80];
  snprintf(line, sizeof(line), "RX[%02X%02X]: %s", mac[4], mac[5], buf);
  if (g_chatLog.size() >= 7) g_chatLog.erase(g_chatLog.begin());
  g_chatLog.push_back(String(line));
  appendDemoChatToSd(String(line));
  g_extDirty = true;
}

static void initEspNow() {
  if (g_espNowReady) return;
  if (WiFi.getMode() == WIFI_OFF) WiFi.mode(WIFI_STA);
  if (esp_now_init() == ESP_OK) {
    esp_now_register_recv_cb(onEspNowRecv);
    esp_now_peer_info_t peer = {};
    memset(peer.peer_addr, 0xFF, 6);
    peer.channel = 0;
    peer.encrypt = false;
    esp_now_add_peer(&peer);
    g_espNowReady = true;
  }
}

static void sendEspNowText(const String& text) {
  initEspNow();
  if (!g_espNowReady) { g_sysMsg = "ESPNOW ERR"; g_extDirty = true; return; }
  uint8_t bcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  String out = text;
  if (out.length() == 0) {
    char buf[40];
    snprintf(buf, sizeof(buf), "LMC-OS PING #%lu", (unsigned long)(++g_chatSeq));
    out = String(buf);
  } else if (out.length() > 60) {
    out = out.substring(0, 60);
  }
  esp_now_send(bcast, (const uint8_t*)out.c_str(), out.length());
  if (g_chatLog.size() >= 7) g_chatLog.erase(g_chatLog.begin());
  g_chatLog.push_back(String("TX: ") + out);
  appendDemoChatToSd(String("TX: ") + out);
  g_sysMsg = "MSG SENT";
  g_extDirty = true;
}

static void sendEspNowPing() { sendEspNowText(""); }

static void drawDemoSubIcon(LovyanGFX& d, int idx, int cx, int cy, uint16_t fg, uint16_t bg) {
  int ox = cx - 12, oy = cy - 12;
  if (idx == 0) { // SCAN: Radar / WiFi Bars
    d.fillRect(cx - 1, cy + 5, 3, 3, fg);
    d.fillRect(ox + 7, oy + 12, 10, 2, fg);
    d.fillRect(ox + 5, oy + 8, 14, 2, fg);
    d.fillRect(ox + 3, oy + 4, 18, 2, fg);
  } else if (idx == 1) { // MIC: 2px Capsule + Stand
    d.fillRect(cx - 3, oy + 3, 6, 10, fg);
    d.fillRect(cx - 1, oy + 5, 2, 6, bg);
    d.fillRect(cx - 5, oy + 10, 2, 4, fg);
    d.fillRect(cx + 3, oy + 10, 2, 4, fg);
    d.fillRect(cx - 4, oy + 14, 8, 2, fg);
    d.fillRect(cx - 1, oy + 16, 2, 3, fg);
    d.fillRect(cx - 4, oy + 19, 8, 2, fg);
  } else if (idx == 2) { // CHAT: 2px Speech Bubble + Dots
    d.fillRect(ox + 2, oy + 4, 20, 13, fg);
    d.fillRect(ox + 4, oy + 6, 16, 9, bg);
    d.fillTriangle(ox + 6, oy + 17, ox + 11, oy + 17, ox + 6, oy + 21, fg);
    d.fillRect(ox + 7, oy + 10, 2, 2, fg);
    d.fillRect(ox + 11, oy + 10, 2, 2, fg);
    d.fillRect(ox + 15, oy + 10, 2, 2, fg);
  } else { // KEYS: 2px Keycap Matrix
    d.fillRect(ox + 2, oy + 5, 20, 14, fg);
    d.fillRect(ox + 4, oy + 7, 16, 10, bg);
    d.fillRect(ox + 6, oy + 9, 3, 2, fg);
    d.fillRect(ox + 10, oy + 9, 3, 2, fg);
    d.fillRect(ox + 14, oy + 9, 4, 2, fg);
    d.fillRect(ox + 7, oy + 13, 10, 2, fg);
  }
}

static void enterDemoSubApp(int mode) {
  g_demoMode = ((mode % 4) + 4) % 4;
  g_demoFull = true;
  g_smallOffsetX = 48.0f;
  setDemoMic(g_demoMode == 1);
  if (g_demoMode == 0) {
    loadDemoScanFromSd();
    if (g_demoScans.empty()) runDemoScan();
  }
  if (g_demoMode == 2) {
    loadDemoChatFromSd();
    initEspNow();
  }
  g_extDirty = true;
}

static int getBarCount() {
  if (g_app == 0) return 3;
  if (g_app == 1) return 2;
  if (g_app == 2) return (int)g_entries.size();
  if (g_app == 3) return 2; // WEB WUI: Start/Stop AP WUI, Rescan
  if (g_app == 4) return 3; // OTA UPD: WiFi OTA Pkg, Flash /lmc-os/update.bin, Reboot
  if (g_app == 5) return 2 + (int)g_ssids.size(); // WIFI NET
  if (g_app == 7) return (g_demoMode == 2) ? 4 : 3; // DEMO
  return 6; // SYS CFG
}

static void saveSdConfig() {
  if (!g_sdReady) return;
  if (!SD.exists("/lmc-os")) SD.mkdir("/lmc-os");
  File f = SD.open("/lmc-os/config.json", FILE_WRITE);
  if (!f) return;
  JsonDocument doc;
  doc["theme"] = g_themeIdx;
  doc["hue"] = g_customHue;
  doc["rot"] = g_extRot;
  doc["inv"] = g_extInvert;
  doc["rgb"] = g_extRgb;
  serializeJson(doc, f);
  f.close();
}

static void loadSdConfig() {
  if (!g_sdReady) return;
  if (!SD.exists("/lmc-os")) SD.mkdir("/lmc-os");
  if (!SD.exists("/lmc-os/config.json")) { saveSdConfig(); return; }
  File f = SD.open("/lmc-os/config.json", FILE_READ);
  if (!f) return;
  JsonDocument doc;
  if (!deserializeJson(doc, f)) {
    g_themeIdx = doc["theme"] | g_themeIdx;
    g_customHue = doc["hue"] | g_customHue;
    g_extRot = doc["rot"] | g_extRot;
    g_extInvert = doc["inv"] | g_extInvert;
    g_extRgb = doc["rgb"] | g_extRgb;
  }
  f.close();
}

static void performWifiOta() {
  if (WiFi.status() != WL_CONNECTED || g_state.fwip.length() < 7) {
    g_sysMsg = "NO WIFI/HOST"; g_extDirty = true; return;
  }
  if (g_state.fwmd5.length() == 32 && g_state.fwmd5 == ESP.getSketchMD5()) {
    g_sysMsg = "UP TO DATE"; g_extDirty = true; return;
  }
  String url = "http://" + g_state.fwip + ":19889/firmware.bin";
  g_sysMsg = "FETCH PKG..."; g_extDirty = true;
  HTTPClient http;
  http.begin(url);
  int code = http.GET();
  if (code == 200) {
    int len = http.getSize();
    if (g_sdReady) {
      if (!SD.exists("/lmc-os")) SD.mkdir("/lmc-os");
      File pkg = SD.open("/lmc-os/update.bin", FILE_WRITE);
      if (pkg) {
        WiFiClient* stream = http.getStreamPtr();
        uint8_t buf[1024];
        int total = 0;
        while (http.connected() && (len <= 0 || total < len)) {
          size_t avail = stream->available();
          if (avail) {
            int n = stream->readBytes(buf, min(avail, sizeof(buf)));
            if (n > 0) { pkg.write(buf, n); total += n; }
          } else delay(2);
          if (len > 0 && total >= len) break;
        }
        pkg.close();
        http.end();
        if (total > 65536) {
          g_sysMsg = "FLASH SD PKG"; g_extDirty = true;
          flashBinFromSd("/lmc-os/update.bin");
          return;
        }
      }
    }
    if (Update.begin(len > 0 ? len : UPDATE_SIZE_UNKNOWN)) {
      size_t written = Update.writeStream(http.getStream());
      if (written > 0 && Update.end(true)) {
        g_sysMsg = "OTA OK REBOOT";
        http.end();
        delay(300);
        ESP.restart();
      } else {
        Update.abort();
        g_sysMsg = "OTA WRITE ERR";
      }
    } else g_sysMsg = "OTA NO SPACE";
  } else {
    g_sysMsg = "HTTP " + String(code);
  }
  http.end();
  g_extDirty = true;
}

// SMALL SCREEN (240x135): Level 1 = Icon Launcher, Level 2 = Horizontal Setting/Action Bars
static void renderSmall() {
  if (!g_canvas) return;
  auto& d = *g_canvas;
  d.fillSprite(cBg());

  // Top Status Bar (Left: App, Mid-Right: TPS, Top-Right: Battery Icon + Inside Number)
  d.setTextSize(1);
  d.setTextColor(cMain(), 0x0000); d.setCursor(6, 6);
  const char* appNames[APP_COUNT] = {"LMC MON", "WIN RES", "SD BOOT", "WEB WUI", "OTA UPD", "WIFI", "PC MIC", "DEMO", "SYS CFG"};
  if (!g_inApp) d.print("LMC-OS");
  else d.printf("< %s", appNames[g_app]);

  d.setTextColor(cMain(), 0x0000); d.setCursor(142, 6);
  if (g_micActive && g_micBg && g_app != 6) d.print("MIC-BG");
  else d.printf("%5.1ft/s", g_dispTps);

  // Top-right Battery Icon (26x11 + nub) with inside numeric %
  uint16_t batCol = g_batPct < 20 ? cWarn() : (g_batChg ? cOk() : cMain());
  d.fillRect(204, 4, 26, 11, batCol);
  d.fillRect(230, 7, 2, 5, batCol);
  char bbuf[4];
  snprintf(bbuf, sizeof(bbuf), "%d", g_batPct);
  int btw = strlen(bbuf) * 6;
  d.setTextColor(0x0000, batCol);
  d.setCursor(204 + (26 - btw) / 2, 6);
  d.print(bbuf);
  d.drawFastHLine(4, 17, 232, cMain());

  if (!g_inApp) {
    // Square glowing rounded-rectangle inverted background framing ONLY the icon
    g_smallOffsetX = springStep(g_smallOffsetX, 0.0f, 0.34f);
    int ox = (int)g_smallOffsetX;
    float targetScroll = (g_app >= 3) ? min(285.0f, (g_app - 3) * 57.0f) : 0.0f;
    g_dockScroll = springStep(g_dockScroll, targetScroll, 0.32f);
    float targetX = 13.0f + g_app * 57.0f - g_dockScroll;
    g_dockX = springStep(g_dockX, targetX, 0.34f);

    d.fillRoundRect((int)g_dockX + ox, 32, 42, 42, 6, cMain());
    for (int i = 0; i < APP_COUNT; i++) {
      int ix = (int)(8.0f + i * 57.0f - g_dockScroll) + ox;
      if (ix < -45 || ix > 235) continue;
      bool sel = (i == g_app);
      d.setTextColor(cMain(), 0x0000);
      d.setCursor(ix + 20, 21);
      d.printf("0%d", i + 1);
      drawAppIcon(d, i, ix + 26, 53, sel ? 0x0000 : cMain(), sel ? 0x0000 : cMain(), sel ? cMain() : 0x0000, 1);
      int tw = strlen(appNames[i]) * 6;
      d.setTextColor(cMain(), 0x0000);
      d.setCursor(ix + (53 - tw) / 2, 80);
      d.print(appNames[i]);
    }
    // 1px left start bar status footer
    d.drawFastVLine(4, 102, 28, cMain());
    d.setTextColor(cMain(), 0x0000); d.setCursor(12, 106);
    d.print("[</>] SEL   [1-9] RUN   [RET] OPEN");
    d.setCursor(12, 118);
    d.printf("EXT-OUT >> %s", appNames[g_app]);
  } else if (g_typingPass || g_typingChat) {
    drawLumenCard(d, 4, 24, 232, 107, 5);
    d.setTextColor(cPeak(), cCard()); d.setCursor(14, 34);
    if (g_typingChat) d.print("ESP-NOW BROADCAST MSG:");
    else d.printf("SSID: %s", g_targetSsid.substring(0, 24).c_str());
    d.drawRoundRect(14, 54, 212, 22, 4, cBorder());
    d.setTextColor(cText(), cCard()); d.setCursor(20, 61);
    d.print((g_typingChat ? g_chatInput : g_passInput) + "_");
    d.setTextColor(cDim(), cCard()); d.setCursor(14, 96);
    d.print(g_typingChat ? "[RET] Send      [ESC/G0] Cancel" : "[RET] Connect   [ESC/G0] Cancel");
  } else if (g_app == 6) {
    // APP 6: Top-Level PC MIC (MicYou-inspired VFD UI, supports BG mode)
    g_smallOffsetX = springStep(g_smallOffsetX, 0.0f, 0.34f);
    int ox = (int)g_smallOffsetX;
    bool wifiOk = (WiFi.status() == WL_CONNECTED);
    const char* stLbl = !g_micActive ? "PAUSED" : (g_micMuted ? "MUTED" : (wifiOk ? "LIVE TX" : "LOCAL"));
    uint16_t pillCol = (!g_micActive || g_micMuted) ? cWarn() : cMain();
    d.fillRoundRect(6 + ox, 21, 56, 13, 3, pillCol);
    d.setTextColor(0x0000, pillCol);
    d.setCursor(10 + ox, 24);
    d.print(stLbl);
    d.setTextColor(cMain(), 0x0000);
    d.setCursor(68 + ox, 24);
    d.printf("G:%.1fx %s", g_micGain, g_micBg ? "BG:ON" : "BG:OF");
    d.setCursor(184 + ox, 24);
    d.printf("%2lup/s", (unsigned long)g_micPktRate);

    d.drawFastVLine(4 + ox, 38, 76, cMain());
    drawSegmentedBar(d, 10 + ox, 38, 222, 8, min(1.0f, g_micRms / 3500.0f));
    for (int i = 0; i < 24; i++) {
      int bx = 12 + ox + i * 9;
      int bh = max(2, min(60, (int)(g_micBars[i] * 60.0f)));
      d.fillRect(bx, 112 - bh, 7, bh, (bh > 46) ? cWarn() : cMain());
    }
    d.setTextColor(cDim(), 0x0000); d.setCursor(4, 122);
    d.print("[RET]Run [M]Mute [B]Bg [</>]Gain");
  } else if (g_app == 7 && !g_demoFull) {
    // Level 2: DEMO 4-Icon Sub-Menu (SCAN / MIC / CHAT / KEYS)
    g_smallOffsetX = springStep(g_smallOffsetX, 0.0f, 0.34f);
    int ox = (int)g_smallOffsetX;
    float targetX = 13.0f + g_demoMode * 57.0f;
    g_demoDockX = springStep(g_demoDockX, targetX, 0.34f);
    d.fillRoundRect((int)g_demoDockX + ox, 32, 42, 42, 6, cMain());
    for (int i = 0; i < 4; i++) {
      int ix = 8 + i * 57 + ox;
      bool sel = (i == g_demoMode);
      d.setTextColor(cMain(), 0x0000);
      d.setCursor(ix + 20, 21);
      d.printf("0%d", i + 1);
      drawDemoSubIcon(d, i, ix + 26, 53, sel ? 0x0000 : cMain(), sel ? cMain() : 0x0000);
      int tw = strlen(DEMO_MODES[i]) * 6;
      d.setTextColor(cMain(), 0x0000);
      d.setCursor(ix + (53 - tw) / 2, 80);
      d.print(DEMO_MODES[i]);
    }
    d.drawFastVLine(4, 102, 28, cMain());
    d.setTextColor(cMain(), 0x0000); d.setCursor(12, 106);
    d.print("[</>] SEL  [1-4] OPEN  [ESC] BACK");
    d.setCursor(12, 118);
    d.printf("DEMO >> %s (FULLSCREEN)", DEMO_MODES[g_demoMode]);
  } else if (g_app == 7 && g_demoFull) {
    // Level 3: Full-Screen DEMO Sub-App on Small Screen (240x135)
    g_smallOffsetX = springStep(g_smallOffsetX, 0.0f, 0.34f);
    int ox = (int)g_smallOffsetX;
    if (g_demoMode == 0) {
      d.drawFastVLine(4 + ox, 22, 92, cMain());
      d.setTextColor(cMain(), 0x0000);
      d.setCursor(10 + ox, 22);
      d.printf("WIFI APs: %d  [R/RET]SCAN", (int)g_demoScans.size());
      if (g_demoScans.empty()) {
        d.setCursor(10 + ox, 54); d.print("No APs. Press [RET] to scan.");
      } else {
        int start = max(0, min(g_demoScanScroll, max(0, (int)g_demoScans.size() - 5)));
        for (int i = start; i < (int)g_demoScans.size() && (i - start) < 5; i++) {
          int ry = 36 + (i - start) * 16;
          auto& it = g_demoScans[i];
          d.setTextColor(cMain(), 0x0000);
          d.setCursor(10 + ox, ry);
          d.printf("%-15s %3lddB", it.ssid.substring(0, 15).c_str(), (long)it.rssi);
          float q = max(0.05f, min(1.0f, (it.rssi + 100) / 65.0f));
          drawSegmentedBar(d, 148 + ox, ry - 1, 86, 9, q);
        }
      }
      d.setTextColor(cDim(), 0x0000); d.setCursor(6, 122);
      d.print("[;/.]Scroll [RET/R]Scan [ESC]Menu");
    } else if (g_demoMode == 1) {
      // MicYou-inspired VFD PC-Mic UI (240x135)
      bool wifiOk = (WiFi.status() == WL_CONNECTED);
      const char* stLbl = !g_micActive ? "PAUSED" : (g_micMuted ? "MUTED" : (wifiOk ? "LIVE TX" : "LOCAL"));
      uint16_t pillCol = (!g_micActive || g_micMuted) ? cWarn() : cMain();
      d.fillRoundRect(6 + ox, 21, 56, 13, 3, pillCol);
      d.setTextColor(0x0000, pillCol);
      d.setCursor(10 + ox, 24);
      d.print(stLbl);
      d.setTextColor(cMain(), 0x0000);
      d.setCursor(68 + ox, 24);
      d.printf("UDP:%u  G:%.1fx", MIC_UDP_PORT, g_micGain);
      d.setCursor(184 + ox, 24);
      d.printf("%2lup/s", (unsigned long)g_micPktRate);

      d.drawFastVLine(4 + ox, 38, 76, cMain());
      drawSegmentedBar(d, 10 + ox, 38, 222, 8, min(1.0f, g_micRms / 3500.0f));
      for (int i = 0; i < 24; i++) {
        int bx = 12 + ox + i * 9;
        int bh = max(2, min(60, (int)(g_micBars[i] * 60.0f)));
        d.fillRect(bx, 112 - bh, 7, bh, (bh > 46) ? cWarn() : cMain());
      }
      d.setTextColor(cDim(), 0x0000); d.setCursor(4, 122);
      d.print("[RET]Run [M]Mute [</>]Gain [ESC]Back");
    } else if (g_demoMode == 2) {
      d.drawFastVLine(4 + ox, 22, 74, cMain());
      d.setTextColor(cMain(), 0x0000);
      int start = max(0, (int)g_chatLog.size() - 5);
      if (g_chatLog.empty()) {
        d.setCursor(10 + ox, 44); d.print("ESP-NOW READY. Type & [RET]!");
      } else {
        for (int i = start; i < (int)g_chatLog.size(); i++) {
          d.setCursor(10 + ox, 24 + (i - start) * 14);
          d.print(g_chatLog[i].substring(0, 36));
        }
      }
      d.drawFastVLine(4 + ox, 100, 16, cMain());
      d.setCursor(10 + ox, 104);
      d.printf("> %s_", g_chatInput.substring(max(0, (int)g_chatInput.length() - 32)).c_str());
      d.setTextColor(cDim(), 0x0000); d.setCursor(6, 122);
      d.print("Type msg + [RET]Send    [ESC]Menu");
    } else {
      const char* mods[5] = {"Aa", "FN", "CTRL", "OPT", "ALT"};
      bool mOn[5] = {g_modShift, g_modFn, g_modCtrl, g_modOpt, g_modAlt};
      for (int i = 0; i < 5; i++) {
        int mx = 6 + ox + i * 46;
        if (mOn[i]) d.fillRoundRect(mx, 24, 42, 18, 4, cMain());
        else d.drawRoundRect(mx, 24, 42, 18, 4, cMain());
        d.setTextColor(mOn[i] ? 0x0000 : cMain(), mOn[i] ? cMain() : 0x0000);
        d.setCursor(mx + (42 - (int)strlen(mods[i]) * 6) / 2, 29);
        d.print(mods[i]);
      }
      d.drawFastVLine(6 + ox, 50, 56, cMain());
      d.setTextColor(cMain(), 0x0000);
      d.setCursor(14 + ox, 54);  d.printf("KEY  : %s", g_lastKeyInfo.c_str());
      d.setCursor(14 + ox, 72);  d.printf("VBAT : %d mV (%d%%)", M5Cardputer.Power.getBatteryVoltage(), g_batPct);
      d.setCursor(14 + ox, 90);  d.printf("HEAP : %u KB", (unsigned)(ESP.getFreeHeap() / 1024));
      d.setTextColor(cDim(), 0x0000); d.setCursor(6, 122);
      d.print("Press any key to test   [ESC]Menu");
    }
  } else {
    // Level 2: Silky Spring-Damped Horizontal Setting / Action Bars
    g_smallOffsetX = springStep(g_smallOffsetX, 0.0f, 0.34f);
    int ox = (int)g_smallOffsetX;
    int cnt = getBarCount();
    if (g_barIdx >= cnt) g_barIdx = max(0, cnt - 1);
    float targetScroll = max(0.0f, (g_barIdx - 2) * 24.0f);
    g_barScroll = springStep(g_barScroll, targetScroll, 0.30f);
    float targetSelY = 24.0f + g_barIdx * 24.0f - g_barScroll;
    g_barSelY = springStep(g_barSelY, targetSelY, 0.36f);

    if (cnt == 0) {
      d.drawFastVLine(6 + ox, 24, 68, cMain());
      d.setTextColor(cMain(), 0x0000); d.setCursor(18 + ox, 58);
      d.print("Empty - press [R] or [ESC]");
    } else {
      // Silky gliding TARS inverted selection pill (no outer thin horizontal box)
      int sy = (int)g_barSelY;
      if (sy >= 20 && sy <= 96) {
        d.fillRect(6 + ox, sy, 228, 19, cMain());
      }
      for (int i = 0; i < cnt; i++) {
        int ry = (int)(24.0f + i * 24.0f - g_barScroll);
        if (ry < 20 || ry > 96) continue;
        bool sel = (i == g_barIdx);
        uint16_t bg = sel ? cMain() : 0x0000;
        uint16_t fg = sel ? 0x0000 : cMain();
        if (!sel) d.drawFastVLine(6 + ox, ry + 2, 15, cMain());
        d.setTextColor(fg, bg);
        d.setCursor(12 + ox, ry + 7);
        if (g_app == 0) {
          if (i == 0) d.printf("1. THEME         : %s", THEME_NAMES[g_themeIdx % 6]);
          else if (i == 1) d.printf("2. BIG SCRN ROT  : %d", g_extRot);
          else d.print("3. RESET SPARKLINES");
        } else if (g_app == 1) {
          if (i == 0) d.printf("1. THEME         : %s", THEME_NAMES[g_themeIdx % 6]);
          else d.print("2. RESET WIN SPARKLINES");
        } else if (g_app == 2) {
          auto& e = g_entries[i];
          char keyTag = (i < 9) ? ('1' + i) : (i == 9 ? '0' : ' ');
          if (keyTag != ' ') d.printf("%c.%s %s", keyTag, e.isDir ? "[D]" : "[B]", e.name.substring(0, 24).c_str());
          else d.printf("  %s %s", e.isDir ? "[D]" : "[B]", e.name.substring(0, 24).c_str());
        } else if (g_app == 3) {
          if (i == 0) d.printf("1. WEB WUI       : %s", g_wuiOn ? "ONLINE" : "START");
          else d.print("2. RESCAN SD ROOT");
        } else if (g_app == 4) {
          bool upd = (g_state.fwmd5.length() == 32 && g_state.fwmd5 != ESP.getSketchMD5());
          if (i == 0) d.printf("1. WIFI OTA PKG  : %s", upd ? "NEW FW!" : "CHECK/RUN");
          else if (i == 1) d.printf("2. FLASH SD PKG  : %s", (g_sdReady && SD.exists("/lmc-os/update.bin")) ? "READY" : "NONE");
          else d.print("3. REBOOT CARDPUTER");
        } else if (g_app == 5) {
          if (i == 0) d.print("1. SCAN WIFI NETWORKS");
          else if (i == 1) d.printf("2. DISCONNECT (%s)", g_wifiIp.c_str());
          else {
            char keyTag = (i < 9) ? ('1' + i) : (i == 9 ? '0' : ' ');
            if (keyTag != ' ') d.printf("%c. %s", keyTag, g_ssids[i - 2].substring(0, 24).c_str());
            else d.printf("   %s", g_ssids[i - 2].substring(0, 24).c_str());
          }
        } else if (g_app == 6) {
          if (i == 0) d.printf("1. DEMO MODE     : %s", DEMO_MODES[g_demoMode % 4]);
          else if (i == 1) {
            if (g_demoMode == 0) d.print("2. RUN WIFI AP SCAN");
            else if (g_demoMode == 1) d.printf("2. MIC CAPTURE   : %s", g_micActive ? "ON" : "OFF");
            else if (g_demoMode == 2) d.print("2. SEND ESP-NOW PING");
            else d.print("2. KEY TEST (TYPE ANY KEY)");
          }
          else if (g_demoMode == 2 && i == 2) d.print("3. TYPE & SEND CHAT MSG");
          else d.printf("%d. CLEAR DEMO LOG", (g_demoMode == 2) ? 4 : 3);
        } else {
          if (i == 0) d.printf("1. ROTATION      : %d", g_extRot);
          else if (i == 1) d.printf("2. INVERT COLOR  : %s", g_extInvert ? "ON" : "OFF");
          else if (i == 2) d.printf("3. RGB / BGR     : %s", g_extRgb ? "RGB" : "BGR");
          else if (i == 3) d.printf("4. LUMEN THEME   : %s", THEME_NAMES[g_themeIdx % 6]);
          else if (i == 4) d.printf("5. CUSTOM HUE    : #%02d", g_customHue + 1);
          else d.print("6. REBOOT CARDPUTER");
        }
      }
    }
    d.fillRoundRect(4, 117, 232, 16, 4, cPanel());
    d.setTextColor(cDim(), cPanel()); d.setCursor(8, 121);
    d.print("[^/v]Bar  [</>/RET]Act  [ESC/G0]Back");
  }
  d.pushSprite(0, 0);
}

// BIG SCREEN (320x240): Strata Big-Pixel UI + TARS Icons + Silky Spring Motion
static void renderExternal() {
  if (!g_extCanvas) return;
  auto& d = *g_extCanvas;
  bool linkAlive = (g_state.lastRxMs > 0) && ((millis() - g_state.lastRxMs) < 6000);
  d.fillSprite(0x0000);
  int ox = (int)g_extOffsetX;

  // Top-left 3-line micro status + Top-right Global Battery & Link
  d.setTextSize(1);
  d.setTextColor(cMain(), 0x0000);
  d.setCursor(8, 4);  d.printf("SD:%s", g_sdReady ? "READY" : "NONE");
  d.setCursor(8, 13); d.printf("LMC:%s", g_state.lmcState.c_str());
  d.setTextColor(linkAlive ? cOk() : cWarn(), 0x0000);
  d.setCursor(8, 22); if (linkAlive) d.printf("*%s:SYNC", g_rxSource.c_str()); else d.print(" LINK:IDLE");

  d.setTextColor(cMain(), 0x0000);
  d.setCursor(252, 4);  d.printf("WUI:%s", g_wuiOn ? "ON" : "OFF");
  d.setCursor(252, 13); d.printf("APP:0%d/09", g_app + 1);

  // Top-center TARS/GreyZone Icon + Centered [// TITLE] (Strata reference layout)
  drawAppIcon(d, g_app, 160 + ox, 19, cMain(), cMain(), 0x0000, 1);
  const char* appOutTitle[APP_COUNT] = {
    "[// LMC-OS TELEMETRY - v1.3]",
    "[// WINDOWS RESOURCES - v1.3]",
    "[// SD BOOT LAUNCHER - v1.3]",
    "[// WEBUI FILE & OTA - v1.3]",
    "[// WIFI INCREMENTAL OTA - v1.3]",
    "[// WIFI NETWORKS - v1.3]",
    "[// PC WIRELESS MIC - v1.3]",
    "[// DEMO TOOLKIT - v1.3]",
    "[// SYS CALIBRATION - v1.3]"
  };
  int titleX = (320 - (int)strlen(appOutTitle[g_app]) * 6) / 2;
  d.setTextColor(cMain(), 0x0000);
  d.setCursor(titleX + ox, 39);
  d.print(appOutTitle[g_app]);
  // Thick glowing horizontal bar (Strata reference signature bar)
  d.fillRect(10, 50, 300, 4, cMain());

  if (g_app == 0) {
    // APP 0: LMC Telemetry Monitor (1px vertical start lines, silky animated bars)
    d.drawFastVLine(8 + ox, 62, 14, cMain());
    d.setTextColor(cMain(), 0x0000); d.setCursor(14 + ox, 65);
    String m = g_state.model;
    if (m.length() > 41) m = m.substring(0, 40) + "~";
    d.printf("MODEL: %s", m.c_str());

    d.drawFastVLine(8 + ox, 84, 64, cMain());
    d.setTextColor(cMain(), 0x0000); d.setCursor(14 + ox, 86); d.printf("GPU0 %.1f/%.0fG", g_dispGpu0, g_state.gpu0TotalGb);
    d.setTextColor(g_state.gpu0Temp >= 80 ? cWarn() : cMain(), 0x0000); d.setCursor(128 + ox, 86); d.printf("%2dC", g_state.gpu0Temp);
    drawSegmentedBar(d, 14 + ox, 98, 136, 10, g_dispGpu0 / max(1.0f, g_state.gpu0TotalGb));
    drawMcuSpark(d, 14 + ox, 112, 136, 34, g_gpu0Hist, max(1.0f, g_state.gpu0TotalGb));

    d.drawFastVLine(163 + ox, 84, 64, cMain());
    d.setTextColor(cMain(), 0x0000); d.setCursor(169 + ox, 86); d.printf("GPU1 %.1f/%.0fG", g_dispGpu1, g_state.gpu1TotalGb);
    d.setTextColor(g_state.gpu1Temp >= 80 ? cWarn() : cMain(), 0x0000); d.setCursor(283 + ox, 86); d.printf("%2dC", g_state.gpu1Temp);
    drawSegmentedBar(d, 169 + ox, 98, 136, 10, g_dispGpu1 / max(1.0f, g_state.gpu1TotalGb));
    drawMcuSpark(d, 169 + ox, 112, 136, 34, g_gpu1Hist, max(1.0f, g_state.gpu1TotalGb));

    d.drawFastVLine(8 + ox, 155, 52, cMain());
    d.setTextColor(cMain(), 0x0000); d.setCursor(14 + ox, 157); d.printf("SPEED: %5.1f tok/s", g_dispTps);
    drawMcuSpark(d, 14 + ox, 169, 170, 36, g_tpsHist, 120.0f);

    d.drawFastVLine(194 + ox, 155, 52, cMain());
    d.setTextColor(cMain(), 0x0000);
    d.setCursor(200 + ox, 159); d.printf("8080:%s 8085:%s", g_state.port8080?"ON":"--", g_state.port8085?"ON":"--");
    d.setCursor(200 + ox, 173); d.printf("8115:%s 3210:%s", g_state.port8115?"ON":"--", g_state.port3210?"ON":"--");
    d.setCursor(200 + ox, 187); d.printf("3220:%s %s", g_state.port3220?"ON":"--", g_state.vivianGear.substring(0, 9).c_str());
  } else if (g_app == 1) {
    // APP 1: Windows Host Resource Monitor
    d.drawFastVLine(8 + ox, 64, 68, cMain());
    d.setTextColor(cMain(), 0x0000); d.setCursor(14 + ox, 66);
    d.printf("HOST CPU : %5.1f %%", g_dispCpu);
    drawSegmentedBar(d, 14 + ox, 78, 136, 10, g_dispCpu / 100.0f);
    drawMcuSpark(d, 14 + ox, 92, 136, 38, g_cpuHist, 100.0f);

    d.drawFastVLine(163 + ox, 64, 68, cMain());
    d.setTextColor(cMain(), 0x0000); d.setCursor(169 + ox, 66);
    d.printf("RAM : %.1f/%.0fG", g_dispRam, g_state.ramt);
    drawSegmentedBar(d, 169 + ox, 78, 136, 10, g_dispRam / max(1.0f, g_state.ramt));
    drawMcuSpark(d, 169 + ox, 92, 136, 38, g_ramHist, max(1.0f, g_state.ramt));

    d.drawFastVLine(8 + ox, 140, 62, cMain());
    d.setTextColor(cMain(), 0x0000);
    d.setCursor(14 + ox, 142); d.printf("DISK C: %3d %%", g_state.dskc);
    drawSegmentedBar(d, 110 + ox, 141, 194, 10, g_state.dskc / 100.0f);
    d.setCursor(14 + ox, 162); d.printf("DISK J: %3d %%", g_state.dskj);
    drawSegmentedBar(d, 110 + ox, 161, 194, 10, g_state.dskj / 100.0f);
    d.setCursor(14 + ox, 184);
    d.printf("HOST IP: %s   OTA: %s", g_state.fwip.length() ? g_state.fwip.c_str() : "--",
             (g_state.fwmd5.length() == 32 && g_state.fwmd5 != ESP.getSketchMD5()) ? "UPDATE!" : "SYNC");
  } else if (g_app == 2) {
    // APP 2: SD Card Output Inspector (with gliding TARS highlight)
    d.drawFastVLine(8 + ox, 64, 140, cMain());
    d.setTextColor(cMain(), 0x0000); d.setCursor(16 + ox, 66);
    d.printf("PATH: %s   ITEMS: %d   [RET]FLASH [D]DEL", g_cwd.c_str(), (int)g_entries.size());
    int start = max(0, g_barIdx - 5);
    if (g_inApp && !g_entries.empty()) {
      int hy = (int)g_extSelY;
      d.fillRect(16 + ox, hy, 292, 11, cMain());
    }
    for (int i = start; i < (int)g_entries.size() && (i - start) < 8; i++) {
      int ry = 84 + (i - start) * 15;
      bool sel = (g_inApp && i == g_barIdx);
      d.setTextColor(sel ? 0x0000 : cMain(), sel ? cMain() : 0x0000); d.setCursor(18 + ox, ry + 1);
      if (g_entries[i].isDir) d.printf("[DIR] %s", g_entries[i].name.substring(0, 34).c_str());
      else d.printf("[BIN] %-26s %6uK", g_entries[i].name.substring(0, 26).c_str(), (unsigned)(g_entries[i].size / 1024));
    }
  } else if (g_app == 3) {
    // APP 3: WEBUI File Manager & Uploader Output
    d.drawFastVLine(8 + ox, 64, 62, cMain());
    d.setTextColor(g_wuiOn ? cOk() : cMain(), 0x0000); d.setCursor(16 + ox, 66);
    d.printf("WUI SERVER : %s", g_wuiOn ? "ONLINE (PORT 80)" : "STOPPED");
    d.setTextColor(cMain(), 0x0000);
    d.setCursor(16 + ox, 84);  d.printf("URL        : http://%s/", g_wifiIp.c_str());
    d.setCursor(16 + ox, 102); d.printf("SD STATUS  : %s", g_sysMsg.substring(0, 32).c_str());
    d.drawFastVLine(8 + ox, 136, 60, cMain());
    d.setCursor(16 + ox, 140); d.print("Capabilities:");
    d.setCursor(16 + ox, 156); d.print("1. Upload .bin / files directly to SD /");
    d.setCursor(16 + ox, 172); d.print("2. Browse & delete SD root files");
    d.setCursor(16 + ox, 188); d.print("3. Browser WebOTA (/ota) firmware flash");
  } else if (g_app == 4) {
    // APP 4: Network Incremental OTA Output
    bool upd = (g_state.fwmd5.length() == 32 && g_state.fwmd5 != ESP.getSketchMD5());
    d.drawFastVLine(8 + ox, 64, 72, cMain());
    d.setTextColor(upd ? cOk() : cMain(), 0x0000); d.setCursor(16 + ox, 66);
    d.printf("OTA STATUS : %s", upd ? "NEW BUILD AVAILABLE!" : "UP TO DATE");
    d.setTextColor(cMain(), 0x0000);
    d.setCursor(16 + ox, 84);  d.printf("HOST OTA   : http://%s:19889/firmware.bin", g_state.fwip.length() ? g_state.fwip.c_str() : "--");
    d.setCursor(16 + ox, 102); d.printf("LOCAL MD5  : %s", ESP.getSketchMD5().c_str());
    d.setCursor(16 + ox, 120); d.printf("HOST  MD5  : %s", g_state.fwmd5.length() ? g_state.fwmd5.c_str() : "--");
    d.drawFastVLine(8 + ox, 146, 48, cMain());
    d.setCursor(16 + ox, 150); d.printf("LAST MSG   : %s", g_sysMsg.substring(0, 32).c_str());
    d.setCursor(16 + ox, 168); d.print("Press [1] or [RET] on small screen to update.");
  } else if (g_app == 5) {
    // APP 5: Wi-Fi Network Scanner & Saved Credentials
    d.drawFastVLine(8 + ox, 64, 34, cMain());
    d.setTextColor(WiFi.status() == WL_CONNECTED ? cOk() : cMain(), 0x0000); d.setCursor(16 + ox, 66);
    d.printf("WIFI LINK : %s   IP: %s", WiFi.status() == WL_CONNECTED ? "CONNECTED" : "AP/IDLE", g_wifiIp.c_str());
    d.setTextColor(cMain(), 0x0000); d.setCursor(16 + ox, 82);
    d.print("Saved credentials auto-join on boot (UDP:19888)");
    d.drawFastVLine(8 + ox, 108, 96, cMain());
    d.setCursor(16 + ox, 110); d.printf("SCANNED SSIDs (%d):", (int)g_ssids.size());
    if (g_inApp && g_barIdx >= 2 && g_barIdx - 2 < (int)g_ssids.size()) {
      int hy = (int)g_extSelY;
      d.fillRect(16 + ox, hy - 1, 292, 10, cMain());
    }
    for (int i = 0; i < (int)g_ssids.size() && i < 6; i++) {
      bool sel = (g_inApp && g_barIdx == i + 2);
      int ry = 126 + i * 13;
      d.setTextColor(sel ? 0x0000 : cMain(), sel ? cMain() : 0x0000);
      d.setCursor(18 + ox, ry);
      d.print(g_ssids[i].substring(0, 38));
    }
  } else if (g_app == 6) {
    // APP 6: Top-Level PC Wireless Mic Dashboard (MicYou-inspired VFD UI)
    bool wifiOk = (WiFi.status() == WL_CONNECTED);
    const char* stLbl = !g_micActive ? "PAUSED" : (g_micMuted ? "MUTED" : (wifiOk ? "LIVE TX" : "NO WIFI"));
    uint16_t pillCol = (!g_micActive || g_micMuted || !wifiOk) ? cWarn() : cMain();
    d.drawFastVLine(8 + ox, 62, 18, cMain());
    d.setTextColor(cMain(), 0x0000);
    d.setCursor(16 + ox, 66);
    String tgt = g_state.fwip.length() >= 7 ? g_state.fwip : String("255.255.255.255");
    d.printf("TARGET: %s:%u   BG: %s", tgt.c_str(), MIC_UDP_PORT, g_micBg ? "ON" : "OFF");

    d.fillRoundRect(10 + ox, 86, 68, 16, 4, pillCol);
    d.setTextColor(0x0000, pillCol);
    d.setCursor(16 + ox, 90);
    d.print(stLbl);
    d.setTextColor(cMain(), 0x0000);
    d.setCursor(86 + ox, 90);
    d.printf("TX: %2lu pkt/s   RMS: %4.0f", (unsigned long)g_micPktRate, g_micRms);

    d.drawFastVLine(8 + ox, 108, 16, cMain());
    d.setCursor(16 + ox, 110);
    d.printf("GAIN: %.1fx", g_micGain);
    drawSegmentedBar(d, 90 + ox, 109, 108, 9, (g_micGain - 0.5f) / 2.5f);
    d.setCursor(208 + ox, 110);
    d.printf("%dkHz 16b MONO", g_micSampleRate / 1000);

    d.drawFastVLine(8 + ox, 128, 74, cMain());
    drawSegmentedBar(d, 16 + ox, 128, 288, 9, min(1.0f, g_micRms / 3500.0f));
    for (int i = 0; i < 24; i++) {
      int bx = 18 + ox + i * 12;
      int bh = max(2, min(56, (int)(g_micBars[i] * 56.0f)));
      d.fillRect(bx, 200 - bh, 8, bh, (bh > 44) ? cWarn() : cMain());
    }
  } else if (g_app == 7) {
    // APP 7: Factory DEMO Toolkit (Scan / Mic Scope / ESP-NOW Chat / Key Matrix)
    d.drawFastVLine(8 + ox, 62, 18, cMain());
    d.setTextColor(cMain(), 0x0000);
    d.setCursor(16 + ox, 66);
    d.printf("MODE: %s   [<] / [>] TO SWITCH", DEMO_MODES[g_demoMode % 4]);

    if (g_demoMode == 0) {
      d.drawFastVLine(8 + ox, 88, 114, cMain());
      d.setCursor(16 + ox, 90);
      d.printf("WIFI SPECTRUM (%d APs)   [2/RET] SCAN", (int)g_demoScans.size());
      if (g_demoScans.empty()) {
        d.setCursor(16 + ox, 114);
        d.print("Press [2] or [RET] on Bar 2 to scan APs.");
      } else {
        for (int i = 0; i < (int)g_demoScans.size() && i < 6; i++) {
          int ry = 108 + i * 15;
          auto& it = g_demoScans[i];
          d.setTextColor(cMain(), 0x0000);
          d.setCursor(16 + ox, ry);
          d.printf("%-16s CH%02d %3lddB", it.ssid.substring(0, 16).c_str(), it.ch, (long)it.rssi);
          float q = max(0.05f, min(1.0f, (it.rssi + 100) / 65.0f));
          drawSegmentedBar(d, 212 + ox, ry - 1, 92, 9, q);
        }
      }
    } else if (g_demoMode == 1) {
      // MicYou-inspired VFD PC-Mic Dashboard (320x240)
      bool wifiOk = (WiFi.status() == WL_CONNECTED);
      const char* stLbl = !g_micActive ? "PAUSED" : (g_micMuted ? "MUTED" : (wifiOk ? "LIVE TX" : "NO WIFI"));
      uint16_t pillCol = (!g_micActive || g_micMuted || !wifiOk) ? cWarn() : cMain();
      d.fillRoundRect(10 + ox, 86, 68, 16, 4, pillCol);
      d.setTextColor(0x0000, pillCol);
      d.setCursor(16 + ox, 90);
      d.print(stLbl);

      d.setTextColor(cMain(), 0x0000);
      d.setCursor(86 + ox, 90);
      String tgt = g_state.fwip.length() >= 7 ? g_state.fwip : String("255.255.255.255");
      d.printf("%s:%u  %2lu pkt/s", tgt.c_str(), MIC_UDP_PORT, (unsigned long)g_micPktRate);

      d.drawFastVLine(8 + ox, 108, 16, cMain());
      d.setCursor(16 + ox, 110);
      d.printf("GAIN: %.1fx", g_micGain);
      drawSegmentedBar(d, 90 + ox, 109, 108, 9, (g_micGain - 0.5f) / 2.5f);
      d.setCursor(208 + ox, 110);
      d.printf("%dkHz 16b MONO", g_micSampleRate / 1000);

      d.drawFastVLine(8 + ox, 128, 74, cMain());
      drawSegmentedBar(d, 16 + ox, 128, 288, 9, min(1.0f, g_micRms / 3500.0f));
      for (int i = 0; i < 24; i++) {
        int bx = 18 + ox + i * 12;
        int bh = max(2, min(56, (int)(g_micBars[i] * 56.0f)));
        d.fillRect(bx, 200 - bh, 8, bh, (bh > 44) ? cWarn() : cMain());
      }
    } else if (g_demoMode == 2) {
      d.drawFastVLine(8 + ox, 88, 114, cMain());
      d.setCursor(16 + ox, 90);
      d.printf("ESP-NOW MAC: %s  (%s)", WiFi.macAddress().c_str(), g_espNowReady ? "READY" : "INIT");
      if (g_chatLog.empty()) {
        d.setCursor(16 + ox, 116);
        d.print("Press [2/RET] on Bar 2 to broadcast PING.");
      } else {
        for (int i = 0; i < (int)g_chatLog.size() && i < 6; i++) {
          d.setCursor(16 + ox, 110 + i * 14);
          d.print(g_chatLog[i].substring(0, 46));
        }
      }
    } else {
      d.drawFastVLine(8 + ox, 88, 114, cMain());
      const char* mods[5] = {"Aa", "FN", "CTRL", "OPT", "ALT"};
      bool mOn[5] = {g_modShift, g_modFn, g_modCtrl, g_modOpt, g_modAlt};
      for (int i = 0; i < 5; i++) {
        int mx = 16 + ox + i * 58;
        if (mOn[i]) d.fillRoundRect(mx, 92, 50, 22, 4, cMain());
        else d.drawRoundRect(mx, 92, 50, 22, 4, cMain());
        d.setTextColor(mOn[i] ? 0x0000 : cMain(), mOn[i] ? cMain() : 0x0000);
        d.setCursor(mx + (50 - (int)strlen(mods[i]) * 6) / 2, 99);
        d.print(mods[i]);
      }
      d.setTextColor(cMain(), 0x0000);
      d.setCursor(16 + ox, 130);
      d.printf("LAST KEY : %s", g_lastKeyInfo.c_str());
      d.setCursor(16 + ox, 150);
      d.printf("VBAT MV  : %d mV   BAT: %d%%", M5Cardputer.Power.getBatteryVoltage(), g_batPct);
      d.setCursor(16 + ox, 170);
      d.printf("UPTIME   : %lu s   HEAP: %u KB", (unsigned long)(millis() / 1000), (unsigned)(ESP.getFreeHeap() / 1024));
    }
  } else {
    // APP 7: SYS Calibration & Theme Output
    d.drawFastVLine(8 + ox, 64, 62, cMain());
    d.setTextColor(cMain(), 0x0000); d.setCursor(16 + ox, 66);
    d.printf("PANEL: ILI9342 320x240  ROT=%d INV=%d RGB=%d", g_extRot, g_extInvert, g_extRgb);
    d.setCursor(16 + ox, 84);
    d.printf("HEAP: %u KB   SD: %s   %s", (unsigned)(ESP.getFreeHeap() / 1024), g_sdReady ? "OK" : "NO", THEME_NAMES[g_themeIdx % 6]);
    d.setCursor(16 + ox, 102);
    d.printf("BAT: %d%% (%s)   CUSTOM HUE: #%02d", g_batPct, g_batChg ? "CHG" : "DISCHG", g_customHue + 1);
    d.drawFastVLine(8 + ox, 134, 62, cMain());
    d.fillRect(16 + ox, 140, 52, 24, cMain());
    d.fillRect(76 + ox, 140, 52, 24, cWarn());
    d.fillRect(136 + ox, 140, 52, 24, cOk());
    d.fillRect(196 + ox, 140, 52, 24, 0x001F);
    d.fillRect(256 + ox, 140, 46, 24, 0xFFFF);
    d.setTextColor(cMain(), 0x0000);
    d.setCursor(16 + ox, 174); d.print("MAIN / RED / GREEN / BLUE / WHITE");
  }

  // Footer Keycap Bar (fits cleanly on 1 line within 320px)
  d.fillRect(10, 214, 300, 2, cMain());
  d.setTextColor(cMain(), 0x0000);
  d.setCursor(10, 222);
  d.printf("IP:%s", g_wifiIp.c_str());
  d.setCursor(148, 222);
  d.print("[</>]APP [;/.]BAR [ESC]BACK");
  d.pushSprite(0, 0);
}

static void handleJsonLine(const String& line, const char* src = "USB") {
  JsonDocument doc;
  if (deserializeJson(doc, line)) return;
  unsigned long now = millis();
  if (strcmp(src, "USB") == 0) g_lastUsbMs = now;
  else g_lastWifiMs = now;
  // Auto-switch priority: USB if active within 4s, otherwise WIFI
  if (g_lastUsbMs > 0 && (now - g_lastUsbMs) < 4000) g_rxSource = "USB";
  else if (g_lastWifiMs > 0 && (now - g_lastWifiMs) < 6000) g_rxSource = "WIFI";
  else g_rxSource = src;
  g_state.lmcState = String(doc["lmc"] | "OK");
  g_state.model = String(doc["model"] | "unknown");
  g_state.port8080 = doc["p8080"] | 0;
  g_state.port8085 = doc["p8085"] | 0;
  g_state.port8115 = doc["p8115"] | 0;
  g_state.port3210 = doc["p3210"] | 0;
  g_state.port3220 = doc["p3220"] | 0;
  g_state.gpu0UsedGb = doc["g0u"] | 0.0f;
  g_state.gpu0TotalGb = doc["g0t"] | 20.0f;
  g_state.gpu0Temp = doc["g0c"] | 0;
  g_state.gpu1UsedGb = doc["g1u"] | 0.0f;
  g_state.gpu1TotalGb = doc["g1t"] | 20.0f;
  g_state.gpu1Temp = doc["g1c"] | 0;
  g_state.vivianGear = String(doc["gear"] | "unknown");
  g_state.tps = doc["tps"] | 0.0f;
  g_state.cpu = doc["cpu"] | 0.0f;
  g_state.ramu = doc["ramu"] | 0.0f;
  g_state.ramt = doc["ramt"] | 64.0f;
  g_state.dskc = doc["dskc"] | 0;
  g_state.dskj = doc["dskj"] | 0;
  if (!doc["fwip"].isNull()) g_state.fwip = String(doc["fwip"].as<const char*>());
  if (!doc["fwmd5"].isNull()) g_state.fwmd5 = String(doc["fwmd5"].as<const char*>());
  g_state.lastRxMs = millis();

  memmove(g_tpsHist,  g_tpsHist + 1,  sizeof(float) * (HIST_N - 1));
  memmove(g_gpu0Hist, g_gpu0Hist + 1, sizeof(float) * (HIST_N - 1));
  memmove(g_gpu1Hist, g_gpu1Hist + 1, sizeof(float) * (HIST_N - 1));
  memmove(g_cpuHist,  g_cpuHist + 1,  sizeof(float) * (HIST_N - 1));
  memmove(g_ramHist,  g_ramHist + 1,  sizeof(float) * (HIST_N - 1));
  g_tpsHist[HIST_N - 1]  = g_state.tps;
  g_gpu0Hist[HIST_N - 1] = g_state.gpu0UsedGb;
  g_gpu1Hist[HIST_N - 1] = g_state.gpu1UsedGb;
  g_cpuHist[HIST_N - 1]  = g_state.cpu;
  g_ramHist[HIST_N - 1]  = g_state.ramu;
  g_extDirty = true;
}

static void saveThemePrefs() {
  g_prefs.begin("lmc_os", false);
  g_prefs.putInt("theme", g_themeIdx);
  g_prefs.putInt("hue", g_customHue);
  g_prefs.end();
  saveSdConfig();
}

static void activateBar(int bar, int dir = 1) {
  if (g_app == 0) {
    if (bar == 0) { g_themeIdx = (g_themeIdx + dir + 6) % 6; saveThemePrefs(); g_extDirty = true; }
    else if (bar == 1) { g_extRot = (g_extRot + dir + 4) & 3; g_extDisp.setRotation(g_extRot); g_extDirty = true; }
    else { memset(g_tpsHist, 0, sizeof(g_tpsHist)); memset(g_gpu0Hist, 0, sizeof(g_gpu0Hist)); memset(g_gpu1Hist, 0, sizeof(g_gpu1Hist)); g_extDirty = true; }
  } else if (g_app == 1) {
    if (bar == 0) { g_themeIdx = (g_themeIdx + dir + 6) % 6; saveThemePrefs(); g_extDirty = true; }
    else { memset(g_cpuHist, 0, sizeof(g_cpuHist)); memset(g_ramHist, 0, sizeof(g_ramHist)); g_extDirty = true; }
  } else if (g_app == 2 && !g_entries.empty()) {
    auto& e = g_entries[bar];
    if (e.isDir) {
      if (e.name == "..") { int sl = g_cwd.lastIndexOf('/'); g_cwd = sl > 0 ? g_cwd.substring(0, sl) : "/"; }
      else g_cwd = fullPathFor(e.name);
      g_barIdx = 0; scanSdDir();
    } else if (e.name.endsWith(".bin")) {
      flashBinFromSd(fullPathFor(e.name));
    }
  } else if (g_app == 3) {
    if (bar == 0) { if (g_wuiOn) stopWui(); else startWuiWithWifi("", ""); }
    else scanSdDir();
  } else if (g_app == 4) {
    if (bar == 0) performWifiOta();
    else if (bar == 1) flashBinFromSd("/lmc-os/update.bin");
    else ESP.restart();
  } else if (g_app == 5) {
    if (bar == 0) scanWifiNetworks();
    else if (bar == 1) stopWui();
    else if (bar - 2 < (int)g_ssids.size()) { g_targetSsid = g_ssids[bar - 2]; g_typingPass = true; g_passInput = ""; }
  } else if (g_app == 7) {
    if (bar == 0) {
      g_demoMode = (g_demoMode + dir + 4) % 4;
      setDemoMic(g_demoMode == 1);
      if (g_demoMode == 0 && g_demoScans.empty()) runDemoScan();
      if (g_demoMode == 2) initEspNow();
      g_extDirty = true;
    } else if (bar == 1) {
      if (g_demoMode == 0) runDemoScan();
      else if (g_demoMode == 1) { setDemoMic(!g_micActive); g_extDirty = true; }
      else if (g_demoMode == 2) sendEspNowPing();
      else { g_lastKeyInfo = "NONE"; g_extDirty = true; }
    } else if (g_demoMode == 2 && bar == 2) {
      g_typingChat = true;
      g_chatInput = "";
    } else {
      g_demoScans.clear();
      g_chatLog.clear();
      memset(g_micBars, 0, sizeof(g_micBars));
      g_micRms = 0.0f;
      g_extDirty = true;
    }
  } else if (g_app == 8) {
    if (bar == 0) { g_extRot = (g_extRot + dir + 4) & 3; g_extDisp.setRotation(g_extRot); saveSdConfig(); g_extDirty = true; }
    else if (bar == 1) { g_extInvert = !g_extInvert; g_extDisp.invertDisplay(g_extInvert); saveSdConfig(); g_extDirty = true; }
    else if (bar == 2) { g_extRgb = !g_extRgb; g_extDisp.setRgbOrder(g_extRgb); saveSdConfig(); g_extDirty = true; }
    else if (bar == 3) { g_themeIdx = (g_themeIdx + dir + 6) % 6; saveThemePrefs(); g_extDirty = true; }
    else if (bar == 4) { g_themeIdx = 5; g_customHue = (g_customHue + dir + 12) % 12; saveThemePrefs(); g_extDirty = true; }
    else if (bar == 5) ESP.restart();
  }
}

static void goBack() {
  if (g_typingPass) { g_typingPass = false; g_passInput = ""; return; }
  if (g_typingChat) { g_typingChat = false; g_chatInput = ""; return; }
  if (g_inApp && g_app == 7 && g_demoFull) {
    releaseSingleToolMemory(7);
    g_demoFull = false;
    g_smallOffsetX = -48.0f;
    g_extDirty = true;
    return;
  }
  if (g_inApp && g_app == 2 && g_cwd != "/") {
    int sl = g_cwd.lastIndexOf('/');
    g_cwd = sl > 0 ? g_cwd.substring(0, sl) : "/";
    g_barIdx = 0; scanSdDir(); return;
  }
  if (g_inApp) {
    if (g_app == 6) {
      if (!g_micBg) releaseSingleToolMemory(6);
    } else {
      releaseSingleToolMemory(g_app);
    }
    g_demoFull = false; g_inApp = false; g_barIdx = 0; g_smallOffsetX = -48.0f; g_extDirty = true;
  }
}

void setup() {
  Serial.begin(115200);
  delay(50);
  Serial.println("[BOOT] LMC-OS start");
  auto cfg = M5.config();
  M5Cardputer.begin(cfg, true);
  Serial.println("[BOOT] M5Cardputer ok");
  if (M5Cardputer.Display.width() < M5Cardputer.Display.height()) {
    M5Cardputer.Display.setRotation((M5Cardputer.Display.getRotation() + 1) & 3);
  }
  M5Cardputer.Display.setBrightness(130);
  g_canvas = new M5Canvas(&M5Cardputer.Display);
  g_canvas->setColorDepth(16);
  g_canvas->createSprite(240, 135);

  pinMode(SD_CS, OUTPUT);
  digitalWrite(SD_CS, HIGH);
  g_extSpi.begin(SPI_SCK, SPI_MISO, SPI_MOSI, SD_CS);
  g_sdReady = SD.begin(SD_CS, g_extSpi, 20000000);
  Serial.printf("[BOOT] SD=%d\n", g_sdReady);
  if (g_sdReady) {
    if (SD.exists("/LMC-Monitor-Cardputer-Adv.bin")) SD.remove("/LMC-Monitor-Cardputer-Adv.bin");
    if (SD.exists("/downloads/LMC-Monitor-Cardputer-Adv.bin")) SD.remove("/downloads/LMC-Monitor-Cardputer-Adv.bin");
    loadSdConfig();
  }

  g_extDisp.init();
  g_extDisp.setRotation(g_extRot);
  if (g_extDisp.width() < g_extDisp.height()) {
    g_extRot = (g_extRot + 1) & 3;
    g_extDisp.setRotation(g_extRot);
  }
  g_extDisp.invertDisplay(g_extInvert);
  g_extDisp.fillScreen(0x0000);
  g_extCanvas = new M5Canvas(&g_extDisp);
  g_extCanvas->setColorDepth(8); // 76.8KB RGB332 proven compatible with Panel_ILI9342
  if (g_extCanvas->createSprite(320, 240) == nullptr) {
    delete g_extCanvas;
    g_extCanvas = nullptr;
  }
  Serial.printf("[BOOT] extCanvas=%p heap=%u\n", g_extCanvas, (unsigned)ESP.getFreeHeap());

  g_prefs.begin("lmc_os", true);
  String savedSsid = g_prefs.getString("ssid", "");
  String savedPass = g_prefs.getString("pass", "");
  g_themeIdx = g_prefs.getInt("theme", 0) % 6;
  g_customHue = g_prefs.getInt("hue", 0) % 12;
  g_prefs.end();
  if (savedSsid.length() > 0) {
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.begin(savedSsid.c_str(), savedPass.c_str());
    g_wifiIp = "JOINING";
  } else {
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.begin(); // Try ESP32 NVS saved Wi-Fi if previously configured
    g_wifiIp = "JOINING";
  }
  if (millis() - g_lastBatMs > 2000 || g_lastBatMs == 0) {
    g_lastBatMs = millis();
    int b = M5Cardputer.Power.getBatteryLevel();
    bool c = M5Cardputer.Power.isCharging();
    if (b >= 0 && (b != g_batPct || c != g_batChg)) {
      g_batPct = b; g_batChg = c; g_extDirty = true;
    }
  }

  renderSmall();
  renderExternal();
  Serial.printf("[BOOT] setup done, freeHeap=%u\n", (unsigned)ESP.getFreeHeap());
}

void loop() {
  M5Cardputer.update();
  if (g_wuiOn) g_web.handleClient();

  if (M5Cardputer.BtnA.wasPressed()) goBack();

  if (M5Cardputer.Keyboard.isChange()) {
    auto st = M5Cardputer.Keyboard.keysState();
    bool modChanged = (g_modFn != st.fn || g_modCtrl != st.ctrl || g_modOpt != st.opt || g_modAlt != st.alt || g_modShift != st.shift);
    g_modFn = st.fn; g_modCtrl = st.ctrl; g_modOpt = st.opt; g_modAlt = st.alt; g_modShift = st.shift;
    if (modChanged && g_app == 7 && g_demoFull && g_demoMode == 3) g_extDirty = true;
    if (M5Cardputer.Keyboard.isPressed()) {
    if (!st.word.empty()) {
      char lc = st.word[0];
      char kbuf[32];
      snprintf(kbuf, sizeof(kbuf), "'%c' (0x%02X)", (lc >= 32 && lc < 127) ? lc : '?', (unsigned char)lc);
      g_lastKeyInfo = String(kbuf);
      if (g_app == 7 && g_demoFull && g_demoMode == 3) g_extDirty = true;
    } else if (st.enter || st.del || st.tab) {
      g_lastKeyInfo = st.enter ? "ENTER" : (st.del ? "DEL" : "TAB");
      if (g_app == 7 && g_demoFull && g_demoMode == 3) g_extDirty = true;
    }
    int oldApp = g_app;
    if (g_typingPass) {
      for (auto c : st.word) {
        if (c == '`' || c == 0x1B) { goBack(); break; }
        g_passInput += c;
      }
      if (st.del && g_passInput.length() > 0) g_passInput.remove(g_passInput.length() - 1);
      if (st.enter) { g_typingPass = false; startWuiWithWifi(g_targetSsid, g_passInput); }
    } else if (!g_inApp) {
      // Level 1: Icon Launcher (9 apps)
      for (auto c : st.word) {
        if (c == ',' || c == ';') { g_app = (g_app + APP_COUNT - 1) % APP_COUNT; g_extDirty = true; }
        else if (c == '/' || c == '.') { g_app = (g_app + 1) % APP_COUNT; g_extDirty = true; }
        else if (c >= '1' && c <= '9') {
          g_app = c - '1'; g_inApp = true; g_barIdx = 0; g_demoFull = false; g_smallOffsetX = 48.0f;
          if (g_app == 2) scanSdDir();
          if (g_app == 6) setDemoMic(true);
          g_extDirty = true;
        }
        else if (c == '`' || c == 0x1B) goBack();
      }
      if (st.tab) { g_app = (g_app + 1) % APP_COUNT; g_extDirty = true; }
      if (st.enter) {
        g_inApp = true; g_barIdx = 0; g_demoFull = false; g_smallOffsetX = 48.0f;
        if (g_app == 2) scanSdDir();
        if (g_app == 6) setDemoMic(true);
        g_extDirty = true;
      }
      if (g_app != oldApp) { if (!g_micBg) setDemoMic(false); g_extDirty = true; }
    } else if (g_app == 6) {
      // Top-level PC MIC Controls
      for (auto c : st.word) {
        if (c == '`' || c == 0x1B) { goBack(); break; }
        else if (c == ' ') { setDemoMic(!g_micActive); g_extDirty = true; }
        else if (c == 'm' || c == 'M') { g_micMuted = !g_micMuted; g_extDirty = true; }
        else if (c == 'b' || c == 'B') { g_micBg = !g_micBg; g_extDirty = true; }
        else if (c == 'r' || c == 'R') { g_micPendingRate = (g_micSampleRate == 24000) ? 16000 : 24000; }
        else if (c == ',') { g_micGain = max(0.5f, g_micGain - 0.5f); g_extDirty = true; }
        else if (c == '/') { g_micGain = min(3.0f, g_micGain + 0.5f); g_extDirty = true; }
      }
      if (st.del) goBack();
      if (st.enter) { setDemoMic(!g_micActive); g_extDirty = true; }
    } else if (g_app == 7 && !g_demoFull) {
      // Level 2: DEMO 4-Icon Sub-Menu
      for (auto c : st.word) {
        if (c == '`' || c == 0x1B) { goBack(); break; }
        else if (c == ',' || c == ';') { g_demoMode = (g_demoMode + 3) % 4; g_extDirty = true; }
        else if (c == '/' || c == '.') { g_demoMode = (g_demoMode + 1) % 4; g_extDirty = true; }
        else if (c >= '1' && c <= '4') { enterDemoSubApp(c - '1'); break; }
      }
      if (st.del) goBack();
      if (st.enter) enterDemoSubApp(g_demoMode);
    } else if (g_app == 7 && g_demoFull) {
      // Level 3: Fullscreen DEMO Sub-App
      bool exited = false;
      for (auto c : st.word) {
        if (c == '`' || c == 0x1B) { goBack(); exited = true; break; }
        if (g_demoMode == 0) {
          if (c == ';') g_demoScanScroll = max(0, g_demoScanScroll - 1);
          else if (c == '.') g_demoScanScroll = min(max(0, (int)g_demoScans.size() - 5), g_demoScanScroll + 1);
          else if (c == 'r' || c == 'R') runDemoScan();
        } else if (g_demoMode == 1) {
          if (c == ' ') { setDemoMic(!g_micActive); g_extDirty = true; }
          else if (c == 'm' || c == 'M') { g_micMuted = !g_micMuted; g_extDirty = true; }
          else if (c == ',') { g_micGain = max(0.5f, g_micGain - 0.5f); g_extDirty = true; }
          else if (c == '/') { g_micGain = min(3.0f, g_micGain + 0.5f); g_extDirty = true; }
        } else if (g_demoMode == 2) {
          if (g_chatInput.length() < 60) g_chatInput += c;
        }
      }
      if (!exited) {
        if (g_demoMode == 2) {
          if (st.del && g_chatInput.length() > 0) g_chatInput.remove(g_chatInput.length() - 1);
          if (st.enter) { sendEspNowText(g_chatInput); g_chatInput = ""; }
        } else if (g_demoMode == 3) {
          // KEYS mode: all keys tested live; only ESC / G0 exits
        } else {
          if (st.del) goBack();
          if (st.enter) {
            if (g_demoMode == 0) runDemoScan();
            else if (g_demoMode == 1) { setDemoMic(!g_micActive); g_extDirty = true; }
          }
        }
      }
    } else {
      // Level 2: Horizontal Setting / Action Bars (Left ',' = -1, Right '/' = +1)
      int cnt = getBarCount();
      for (auto c : st.word) {
        if (c == '`' || c == 0x1B) { goBack(); break; }
        else if (c == ';') { if (cnt > 0) { g_barIdx = (g_barIdx - 1 + cnt) % cnt; g_extDirty = true; } }
        else if (c == '.') { if (cnt > 0) { g_barIdx = (g_barIdx + 1) % cnt; g_extDirty = true; } }
        else if (c == ',') activateBar(g_barIdx, -1);
        else if (c == '/') activateBar(g_barIdx, 1);
        else if ((c >= '1' && c <= '9') || c == '0') {
          int idx = (c == '0') ? 9 : (c - '1');
          if (idx < cnt) { g_barIdx = idx; activateBar(g_barIdx, 1); }
        }
        else if ((c == 'r' || c == 'R') && g_app == 2) scanSdDir();
        else if ((c == 'd' || c == 'D') && g_app == 2 && !g_entries.empty() && !g_entries[g_barIdx].isDir) {
          SD.remove(fullPathFor(g_entries[g_barIdx].name)); scanSdDir();
        }
      }
      if (st.del) goBack();
      if (st.enter && cnt > 0) activateBar(g_barIdx, 1);
    }
    }
  }

  // Core-0 FreeRTOS task handles continuous double-buffered DMA MIC + UDP:19890 streaming
  if (g_micPendingRate != 0) {
    int nr = g_micPendingRate;
    g_micPendingRate = 0;
    if (nr != g_micSampleRate) {
      g_micSampleRate = nr;
      if (g_micActive) { setDemoMic(false); setDemoMic(true); }
      g_extDirty = true;
    }
  }
  if (g_micUiDirty) {
    g_micUiDirty = false;
    g_extDirty = true;
  }

  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\n') {
      g_rxBuf.trim();
      if (g_rxBuf.length() > 2) handleJsonLine(g_rxBuf, "USB");
      g_rxBuf = "";
    } else if (ch != '\r' && g_rxBuf.length() < 512) {
      g_rxBuf += ch;
    }
  }

  if (WiFi.status() == WL_CONNECTED) {
    if (!g_udpStarted || g_wifiIp == "JOINING" || g_wifiIp == "OFF") {
      g_wifiIp = WiFi.localIP().toString();
      g_udp.begin(TELEM_UDP_PORT);
      g_udpStarted = true;
      g_extDirty = true;
    }
    int pktSize = g_udp.parsePacket();
    if (pktSize > 0 && pktSize < 1024) {
      char buf[1024];
      int n = g_udp.read(buf, sizeof(buf) - 1);
      if (n > 0) {
        buf[n] = '\0';
        String s(buf);
        s.trim();
        if (s.length() > 2) handleJsonLine(s, "WIFI");
      }
    }
  }

  float oldG0 = g_dispGpu0, oldG1 = g_dispGpu1, oldTp = g_dispTps, oldCpu = g_dispCpu, oldRam = g_dispRam;
  float oldEs = g_extSelY;
  g_dispGpu0 = springStep(g_dispGpu0, g_state.gpu0UsedGb, 0.25f);
  g_dispGpu1 = springStep(g_dispGpu1, g_state.gpu1UsedGb, 0.25f);
  g_dispTps  = springStep(g_dispTps,  g_state.tps,        0.30f);
  g_dispCpu  = springStep(g_dispCpu,  g_state.cpu,        0.25f);
  g_dispRam  = springStep(g_dispRam,  g_state.ramu,       0.25f);
  g_extOffsetX = 0.0f;
  float targetExtSelY = (g_app == 2) ? (84.0f + min(5, g_barIdx) * 15.0f) : (126.0f + max(0, min(5, g_barIdx - 2)) * 13.0f);
  g_extSelY = springStep(g_extSelY, targetExtSelY, 0.36f);
  if (fabsf(oldG0 - g_dispGpu0) > 0.02f || fabsf(oldG1 - g_dispGpu1) > 0.02f || fabsf(oldTp - g_dispTps) > 0.1f ||
      fabsf(oldCpu - g_dispCpu) > 0.2f || fabsf(oldRam - g_dispRam) > 0.05f ||
      fabsf(oldEs - g_extSelY) > 0.2f) {
    g_extDirty = true;
  }

  if (millis() - g_lastBatMs > 2000 || g_lastBatMs == 0) {
    g_lastBatMs = millis();
    int b = M5Cardputer.Power.getBatteryLevel();
    bool c = M5Cardputer.Power.isCharging();
    if (b >= 0 && (b != g_batPct || c != g_batChg)) {
      g_batPct = b; g_batChg = c; g_extDirty = true;
    }
  }

  renderSmall();
  if (g_extDirty) {
    renderExternal();
    g_extDirty = false;
  }
  static unsigned long lastHbMs = 0;
  if (millis() - lastHbMs > 1000) {
    lastHbMs = millis();
    Serial.printf("[LOOP] ms=%lu heap=%u app=%d inApp=%d\n", lastHbMs, (unsigned)ESP.getFreeHeap(), g_app, (int)g_inApp);
  }
  delay(16);
}
