#include <M5Cardputer.h>
#include <ArduinoJson.h>
#include <lgfx/v1/panel/Panel_ILI9342.hpp>

// External 14-pin SPI TFT (320x240 ILI9341/ST7789 on Cardputer-Adv EXT 2.54-14P)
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
    b.pin_sclk = 40;
    b.pin_mosi = 14;
    b.pin_miso = 39;
    b.pin_dc   = 6;
    _extBus.config(b);
    _extPanel.setBus(&_extBus);

    auto p = _extPanel.config();
    p.pin_cs = 5;
    p.pin_rst = 3;
    p.pin_busy = -1;
    p.panel_width = 240;
    p.panel_height = 320;
    p.offset_x = 0;
    p.offset_y = 0;
    p.offset_rotation = 0;
    p.readable = false;
    p.invert = false;
    p.rgb_order = false;
    p.dlen_16bit = false;
    p.bus_shared = false;
    _extPanel.config(p);
    setPanel(&_extPanel);
  }
};

static LGFX_External g_extDisp;
static M5Canvas* g_canvas = nullptr;     // 240x135 built-in
static M5Canvas* g_extCanvas = nullptr;  // 320x240 external

struct TelemetryState {
  String lmcState = "WAIT";
  String model = "waiting USB...";
  int port8080 = 0;
  int port8085 = 0;
  int port8115 = 0;
  int port3210 = 0;
  int port3220 = 0;
  float gpu0UsedGb = 0.0f;
  float gpu0TotalGb = 20.0f;
  int gpu0Temp = 0;
  float gpu1UsedGb = 0.0f;
  float gpu1TotalGb = 20.0f;
  int gpu1Temp = 0;
  String vivianGear = "unknown";
  float tps = 0.0f;
  unsigned long lastRxMs = 0;
};

static TelemetryState g_state;
static int g_page = 0;
static bool g_tarsCyan = false; // false = Vivid Strata Amber, true = Vivid TARS Cyan
static String g_rxBuf;

// Real TPS history ring buffer (strictly populated from real telemetry packets)
static const int TPS_HIST_N = 20;
static float g_tpsHist[TPS_HIST_N] = {0};

// Vivid Glowing Phosphor Palette (Strata Amber / TARS Cyan)
static uint16_t cBg()     { return g_tarsCyan ? 0x0021 : 0x0800; } // Deep phosphor void
static uint16_t cPanel()  { return g_tarsCyan ? 0x0104 : 0x2080; } // Warm header/card tint
static uint16_t cHalo()   { return g_tarsCyan ? 0x028A : 0x6180; } // Outer glow halo
static uint16_t cBorder() { return g_tarsCyan ? 0x05F7 : 0xFD20; } // Vivid frame border
static uint16_t cText()   { return g_tarsCyan ? 0x07FF : 0xFE60; } // Vivid glowing primary
static uint16_t cPeak()   { return g_tarsCyan ? 0xDFFF : 0xFFE6; } // Hot phosphor core
static uint16_t cDim()    { return g_tarsCyan ? 0x032C : 0x8240; } // Labels / inactive

static void drawGlowBox(LovyanGFX& d, int x, int y, int w, int h) {
  d.drawRect(x, y, w, h, cHalo());
  d.drawRect(x + 1, y + 1, w - 2, h - 2, cBorder());
}

static void drawGlowBar(LovyanGFX& d, int x, int y, int w, int h, float ratio) {
  ratio = max(0.0f, min(1.0f, ratio));
  d.drawRect(x, y, w, h, cHalo());
  d.fillRect(x + 1, y + 1, w - 2, h - 2, cBg());
  const int segs = 24;
  const int gap = 2;
  int innerW = w - 4;
  int segW = max(1, (innerW - (segs - 1) * gap) / segs);
  int lit = (int)(ratio * segs + 0.5f);
  for (int i = 0; i < segs; i++) {
    int sx = x + 2 + i * (segW + gap);
    uint16_t col = (i < lit) ? ((i >= segs - 3) ? cPeak() : cText()) : cHalo();
    d.fillRect(sx, y + 2, segW, h - 4, col);
  }
}

static void drawRealTpsBars(LovyanGFX& d, int x, int y, int w, int h) {
  drawGlowBox(d, x, y, w, h);
  float maxTps = 30.0f;
  for (int i = 0; i < TPS_HIST_N; i++) {
    if (g_tpsHist[i] > maxTps) maxTps = g_tpsHist[i];
  }
  int barW = max(2, (w - 8) / TPS_HIST_N - 1);
  for (int i = 0; i < TPS_HIST_N; i++) {
    int bh = (int)((g_tpsHist[i] / maxTps) * (h - 8));
    int bx = x + 4 + i * (barW + 1);
    if (bh > 0) {
      d.fillRect(bx, y + h - 4 - bh, barW, bh, (i == TPS_HIST_N - 1) ? cPeak() : cText());
    } else {
      d.drawFastHLine(bx, y + h - 4, barW, cHalo());
    }
  }
}

static void renderSmall() {
  if (!g_canvas) return;
  auto& d = *g_canvas;
  bool linkAlive = (g_state.lastRxMs > 0) && ((millis() - g_state.lastRxMs) < 6000);
  d.fillSprite(cBg());
  drawGlowBox(d, 0, 0, 240, 135);

  // Header
  d.fillRect(2, 2, 236, 17, cPanel());
  d.drawFastHLine(2, 19, 236, cBorder());
  d.setTextSize(1);
  d.setTextColor(cPeak(), cPanel());
  d.setCursor(7, 7);
  if (g_page == 0) d.print("[// LMC MONITOR]");
  else if (g_page == 1) d.print("[// DUAL RTX 3080 20G]");
  else d.print("[// VIVIAN & TARS]");

  d.setCursor(164, 7);
  d.setTextColor(linkAlive ? cPeak() : cDim(), cPanel());
  d.printf("%s %d/3", linkAlive ? "LINK" : "WAIT", g_page + 1);

  if (g_page == 0) {
    d.setTextColor(cDim(), cBg());
    d.setCursor(7, 25); d.print("MODEL");
    d.setTextColor(cPeak(), cBg());
    d.setCursor(43, 25);
    String m = g_state.model;
    if (m.length() > 31) m = m.substring(0, 30) + "~";
    d.print(m);

    d.drawFastHLine(6, 36, 228, cHalo());
    d.setTextColor(cDim(), cBg()); d.setCursor(7, 41); d.print("GW:8080");
    d.setTextColor(g_state.port8080 ? cPeak() : cHalo(), cBg()); d.print(g_state.port8080 ? " [ON]" : " [--]");

    d.setTextColor(cDim(), cBg()); d.setCursor(92, 41); d.print("TPS");
    d.setTextColor(cPeak(), cBg()); d.printf(" %5.1f", g_state.tps);

    d.setTextColor(cDim(), cBg()); d.setCursor(7, 54); d.print("ED:8085");
    d.setTextColor(g_state.port8085 ? cText() : cHalo(), cBg()); d.print(g_state.port8085 ? " [ON]" : " [--]");

    d.setTextColor(cDim(), cBg()); d.setCursor(92, 54); d.print("MN:8115");
    d.setTextColor(g_state.port8115 ? cText() : cHalo(), cBg()); d.print(g_state.port8115 ? " [ON]" : " [--]");

    drawRealTpsBars(d, 166, 39, 68, 25);

    d.setTextColor(cText(), cBg());
    d.setCursor(7, 70); d.printf("GPU0  %.1f/%.0fG   %2dC", g_state.gpu0UsedGb, g_state.gpu0TotalGb, g_state.gpu0Temp);
    drawGlowBar(d, 6, 80, 228, 10, g_state.gpu0UsedGb / max(1.0f, g_state.gpu0TotalGb));

    d.setCursor(7, 94); d.printf("GPU1  %.1f/%.0fG   %2dC", g_state.gpu1UsedGb, g_state.gpu1TotalGb, g_state.gpu1Temp);
    drawGlowBar(d, 6, 104, 228, 10, g_state.gpu1UsedGb / max(1.0f, g_state.gpu1TotalGb));
  } else if (g_page == 1) {
    d.setTextColor(cPeak(), cBg()); d.setCursor(7, 26); d.print("GPU 0 // PRIMARY");
    d.setTextColor(cText(), cBg()); d.setCursor(7, 39);
    d.printf("VRAM %.2f / %.0f GB   TEMP %2d C", g_state.gpu0UsedGb, g_state.gpu0TotalGb, g_state.gpu0Temp);
    drawGlowBar(d, 6, 51, 228, 15, g_state.gpu0UsedGb / max(1.0f, g_state.gpu0TotalGb));

    d.setTextColor(cPeak(), cBg()); d.setCursor(7, 75); d.print("GPU 1 // SECONDARY");
    d.setTextColor(cText(), cBg()); d.setCursor(7, 88);
    d.printf("VRAM %.2f / %.0f GB   TEMP %2d C", g_state.gpu1UsedGb, g_state.gpu1TotalGb, g_state.gpu1Temp);
    drawGlowBar(d, 6, 100, 228, 15, g_state.gpu1UsedGb / max(1.0f, g_state.gpu1TotalGb));
  } else {
    d.setTextColor(cDim(), cBg()); d.setCursor(10, 30); d.print("TARS :3210");
    d.setTextColor(g_state.port3210 ? cPeak() : cHalo(), cBg()); d.setCursor(96, 30);
    d.print(g_state.port3210 ? "[ ONLINE ]" : "[ OFFLINE ]");

    d.setTextColor(cDim(), cBg()); d.setCursor(10, 48); d.print("DSH  :3220");
    d.setTextColor(g_state.port3220 ? cPeak() : cHalo(), cBg()); d.setCursor(96, 48);
    d.print(g_state.port3220 ? "[ ONLINE ]" : "[ OFFLINE ]");

    d.setTextColor(cDim(), cBg()); d.setCursor(10, 70); d.print("GEAR");
    d.setTextColor(cPeak(), cBg()); d.setCursor(96, 70); d.print(g_state.vivianGear);

    d.setTextColor(cDim(), cBg()); d.setCursor(10, 88); d.print("LMC");
    d.setTextColor(cText(), cBg()); d.setCursor(96, 88); d.print(g_state.lmcState);
  }

  // Footer
  d.drawFastHLine(2, 119, 236, cBorder());
  d.fillRect(2, 120, 236, 13, cPanel());
  d.setTextColor(cText(), cPanel());
  d.setCursor(6, 123);
  d.print("[1]LMC [2]GPU [3]VIV [C]COL [FN+ESC]");
  d.pushSprite(0, 0);
}

static void renderExternal() {
  if (!g_extCanvas) return;
  auto& d = *g_extCanvas;
  bool linkAlive = (g_state.lastRxMs > 0) && ((millis() - g_state.lastRxMs) < 6000);
  d.fillSprite(cBg());
  drawGlowBox(d, 0, 0, 320, 240);

  // Header
  d.fillRect(2, 2, 316, 24, cPanel());
  d.drawFastHLine(2, 26, 316, cBorder());
  d.setTextSize(1);
  d.setTextColor(cPeak(), cPanel());
  d.setCursor(10, 10);
  d.print("[// LMC & TARS TELEMETRY TERMINAL]");
  d.setCursor(252, 10);
  d.setTextColor(linkAlive ? cPeak() : cDim(), cPanel());
  d.print(linkAlive ? "USB:SYNC" : "USB:WAIT");

  // Active Model Box
  drawGlowBox(d, 8, 32, 304, 34);
  d.setTextColor(cDim(), cBg()); d.setCursor(16, 38); d.print("ACTIVE MODEL");
  d.setTextColor(cPeak(), cBg()); d.setCursor(16, 50);
  String m = g_state.model;
  if (m.length() > 46) m = m.substring(0, 45) + "~";
  d.print(m);

  // Left: Dual 3080 GPUs
  drawGlowBox(d, 8, 72, 190, 104);
  d.setTextColor(cPeak(), cBg()); d.setCursor(16, 79); d.print("DUAL RTX 3080 20G");
  d.setTextColor(cText(), cBg()); d.setCursor(16, 94);
  d.printf("GPU0: %.1f/%.0fG (%2dC)", g_state.gpu0UsedGb, g_state.gpu0TotalGb, g_state.gpu0Temp);
  drawGlowBar(d, 16, 106, 174, 14, g_state.gpu0UsedGb / max(1.0f, g_state.gpu0TotalGb));

  d.setCursor(16, 130);
  d.printf("GPU1: %.1f/%.0fG (%2dC)", g_state.gpu1UsedGb, g_state.gpu1TotalGb, g_state.gpu1Temp);
  drawGlowBar(d, 16, 142, 174, 14, g_state.gpu1UsedGb / max(1.0f, g_state.gpu1TotalGb));

  // Right: Real TPS Chart
  d.setTextColor(cPeak(), cBg()); d.setCursor(206, 74); d.printf("TPS: %.1f", g_state.tps);
  drawRealTpsBars(d, 204, 86, 108, 90);

  // Bottom: Services & VIVIAN
  drawGlowBox(d, 8, 182, 304, 38);
  d.setTextColor(cDim(), cBg()); d.setCursor(16, 189); d.print("8080:");
  d.setTextColor(g_state.port8080 ? cPeak() : cHalo(), cBg()); d.print(g_state.port8080 ? "UP " : "-- ");
  d.setTextColor(cDim(), cBg()); d.print("8085:");
  d.setTextColor(g_state.port8085 ? cText() : cHalo(), cBg()); d.print(g_state.port8085 ? "UP " : "-- ");
  d.setTextColor(cDim(), cBg()); d.print("8115:");
  d.setTextColor(g_state.port8115 ? cText() : cHalo(), cBg()); d.print(g_state.port8115 ? "UP " : "-- ");
  d.setTextColor(cDim(), cBg()); d.print("3210:");
  d.setTextColor(g_state.port3210 ? cPeak() : cHalo(), cBg()); d.print(g_state.port3210 ? "UP " : "-- ");
  d.setTextColor(cDim(), cBg()); d.print("3220:");
  d.setTextColor(g_state.port3220 ? cPeak() : cHalo(), cBg()); d.print(g_state.port3220 ? "UP" : "--");

  d.setTextColor(cDim(), cBg()); d.setCursor(16, 204); d.print("GEAR: ");
  d.setTextColor(cPeak(), cBg()); d.print(g_state.vivianGear);
  d.setTextColor(cDim(), cBg()); d.setCursor(180, 204); d.print("LMC: ");
  d.setTextColor(cText(), cBg()); d.print(g_state.lmcState);

  d.fillRect(2, 224, 316, 14, cPanel());
  d.setTextColor(cText(), cPanel()); d.setCursor(10, 227);
  d.print("[C] TOGGLE AMBER/CYAN   [FN+ESC] REBOOT LAUNCHER");
  d.pushSprite(0, 0);
}

static void renderAll() {
  renderSmall();
  renderExternal();
}

static void handleJsonLine(const String& line) {
  JsonDocument doc;
  DeserializationError err = deserializeJson(doc, line);
  if (err) return;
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
  g_state.lastRxMs = millis();

  memmove(g_tpsHist, g_tpsHist + 1, sizeof(float) * (TPS_HIST_N - 1));
  g_tpsHist[TPS_HIST_N - 1] = g_state.tps;
  renderAll();
}

void setup() {
  auto cfg = M5.config();
  M5Cardputer.begin(cfg, true);
  if (M5Cardputer.Display.width() < M5Cardputer.Display.height()) {
    M5Cardputer.Display.setRotation((M5Cardputer.Display.getRotation() + 1) & 3);
  }
  M5Cardputer.Display.setBrightness(130);
  g_canvas = new M5Canvas(&M5Cardputer.Display);
  g_canvas->setColorDepth(16);
  g_canvas->createSprite(240, 135);

  // Initialize external 14-pin SPI display
  g_extDisp.init();
  g_extDisp.setRotation(1);
  g_extCanvas = new M5Canvas(&g_extDisp);
  g_extCanvas->setColorDepth(16);
  if (g_extCanvas->createSprite(320, 240) == nullptr) {
    delete g_extCanvas;
    g_extCanvas = nullptr;
  }

  Serial.begin(115200);
  renderAll();
}

void loop() {
  M5Cardputer.update();

  if (M5Cardputer.Keyboard.isChange() && M5Cardputer.Keyboard.isPressed()) {
    auto status = M5Cardputer.Keyboard.keysState();
    for (auto c : status.word) {
      if (c == '1') g_page = 0;
      else if (c == '2') g_page = 1;
      else if (c == '3') g_page = 2;
      else if (c == 'c' || c == 'C') g_tarsCyan = !g_tarsCyan;
      else if (status.fn && (c == '`' || c == '~' || c == 0x1B)) {
        esp_restart();
      }
    }
    if (status.fn && status.del) {
      esp_restart();
    }
    if (status.tab || status.enter) {
      g_page = (g_page + 1) % 3;
    }
    renderAll();
  }

  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\n') {
      g_rxBuf.trim();
      if (g_rxBuf.length() > 2) handleJsonLine(g_rxBuf);
      g_rxBuf = "";
    } else if (ch != '\r' && g_rxBuf.length() < 512) {
      g_rxBuf += ch;
    }
  }

  delay(25);
}
