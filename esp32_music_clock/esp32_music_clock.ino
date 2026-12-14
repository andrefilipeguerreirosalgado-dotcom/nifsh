/*
  ESP32-2432S028 ("Cheap Yellow Display")
  MP3 player (SD card -> Bluetooth headphones) + Clock + phone web remote
  Wi-Fi, headphones and timezone are chosen on the touchscreen (Setup tab) and saved in flash.

  ARDUINO IDE SETUP (only if you do not use the .bat installer)
  - Board: "ESP32 Dev Module"
  - Tools > Partition Scheme: "Huge APP (3MB No OTA/1MB SPIFFS)"
  - Arduino-ESP32 core: 2.0.17 recommended
  - Libraries: LovyanGFX, ESP32-A2DP (pschatzmann),
               arduino-libhelix (GitHub ZIP: github.com/pschatzmann/arduino-libhelix)

  FIRST START
  - No headphones saved yet, so it opens the Bluetooth list. Put your headphones in pairing
    mode, tap their name, the board restarts. Then go to Setup to pick Wi-Fi and timezone.

  USAGE
  - Music tab: tap a folder -> plays all .mp3 in it. Play/Pause, Vol-, Vol+, < prev, > next.
  - Clock tab: time from the internet. Tap the screen to change brightness.
  - Setup tab: Wi-Fi (scan + on-screen keyboard), Bluetooth headphones, Timezone.
  - Phone: open http://esp-music.local (or the IP shown on Clock/Setup), same Wi-Fi.

  NOTES
  - Bluetooth audio is fixed at 44.1 kHz. Other sample rates are resampled roughly.
  - Use plain ASCII file/folder names (accents show as garbage on screen).
  - Changing headphones restarts the board (needed to scan for Bluetooth devices).
  - If colors look inverted, change PANEL_INVERT. If touch is wrong, set TOUCH_DEBUG true
    (draws a dot where it thinks you touched) and try the SWAP/INV flags.
*/

#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <SPI.h>
#include <SD.h>
#include <time.h>
#include <vector>
#include <algorithm>
#define LGFX_USE_V1
#include <LovyanGFX.hpp>
#include "BluetoothA2DPSource.h"
#include "MP3DecoderHelix.h"

using namespace libhelix;

// ===================== CONFIG =====================
#define PANEL_INVERT     false
#define PANEL_RGB_ORDER  false
#define TOUCH_DEBUG      false
#define TOUCH_SWAP_XY    true
#define TOUCH_INV_X      false
#define TOUCH_INV_Y      false
const int TX_MIN = 200, TX_MAX = 3800, TY_MIN = 200, TY_MAX = 3800;
// ==================================================

// ---------- Pins (ESP32-2432S028) ----------
#define SD_CS 5
#define SD_SCK 18
#define SD_MISO 19
#define SD_MOSI 23
#define T_CLK 25
#define T_MOSI 32
#define T_MISO 39
#define T_CS 33
#define T_IRQ 36

// ---------- Timezones ----------
struct TzEntry { const char* label; const char* posix; };
const TzEntry TZS[] = {
  {"Lisbon (WET)", "WET0WEST,M3.5.0/1,M10.5.0"},
  {"Azores", "AZOT1AZOST,M3.5.0/0,M10.5.0/1"},
  {"London (GMT)", "GMT0BST,M3.5.0/1,M10.5.0"},
  {"Madrid/Paris/Berlin", "CET-1CEST,M3.5.0,M10.5.0/3"},
  {"Athens/Helsinki", "EET-2EEST,M3.5.0/3,M10.5.0/4"},
  {"Moscow", "MSK-3"},
  {"Dubai", "<+04>-4"},
  {"India", "IST-5:30"},
  {"Tokyo", "JST-9"},
  {"Sydney", "AEST-10AEDT,M10.1.0,M4.1.0/3"},
  {"Brasilia", "<-03>3"},
  {"New York (EST)", "EST5EDT,M3.2.0,M11.1.0"},
  {"Chicago (CST)", "CST6CDT,M3.2.0,M11.1.0"},
  {"Denver (MST)", "MST7MDT,M3.2.0,M11.1.0"},
  {"Los Angeles (PST)", "PST8PDT,M3.2.0,M11.1.0"},
  {"UTC", "UTC0"}
};
const int TZN = sizeof(TZS) / sizeof(TZS[0]);

// ---------- Display (LovyanGFX) ----------
class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ILI9341 _panel;
  lgfx::Bus_SPI _bus;
  lgfx::Light_PWM _light;
public:
  LGFX() {
    {
      auto c = _bus.config();
      c.spi_host = SPI2_HOST;
      c.spi_mode = 0;
      c.freq_write = 40000000;
      c.freq_read = 16000000;
      c.spi_3wire = false;
      c.use_lock = true;
      c.dma_channel = 1;
      c.pin_sclk = 14;
      c.pin_mosi = 13;
      c.pin_miso = 12;
      c.pin_dc = 2;
      _bus.config(c);
      _panel.setBus(&_bus);
    }
    {
      auto c = _panel.config();
      c.pin_cs = 15;
      c.pin_rst = -1;
      c.pin_busy = -1;
      c.memory_width = 240;
      c.memory_height = 320;
      c.panel_width = 240;
      c.panel_height = 320;
      c.offset_x = 0;
      c.offset_y = 0;
      c.offset_rotation = 0;
      c.readable = true;
      c.invert = PANEL_INVERT;
      c.rgb_order = PANEL_RGB_ORDER;
      c.dlen_16bit = false;
      c.bus_shared = false;
      _panel.config(c);
    }
    {
      auto c = _light.config();
      c.pin_bl = 21;
      c.invert = false;
      c.freq = 44100;
      c.pwm_channel = 7;
      _light.config(c);
      _panel.setLight(&_light);
    }
    setPanel(&_panel);
  }
};

LGFX tft;
SPIClass sdSPI(VSPI);
SemaphoreHandle_t sdMutex;
BluetoothA2DPSource a2dp;
MP3DecoderHelix mp3;
WebServer server(80);
Preferences prefs;

// ---------- Saved settings ----------
String wifiSsid, wifiPass, btName;
int tzIdx = 0;
bool btScanMode = false;
bool servicesStarted = false;

// ---------- Bluetooth scan results ----------
const int BT_MAX = 16;
char btNames[BT_MAX][33];
volatile int btCount = 0;

bool btScanCb(const char* ssid, esp_bd_addr_t addr, int rssi) {
  if (!ssid || !ssid[0]) return false;
  for (int i = 0; i < btCount; i++)
    if (strcmp(btNames[i], ssid) == 0) return false;
  if (btCount < BT_MAX) {
    strncpy(btNames[btCount], ssid, 32);
    btNames[btCount][32] = 0;
    btCount = btCount + 1;
  }
  return false;  // scan only, never connect while scanning
}

// ---------- Player state ----------
bool sdOK = false;
std::vector<String> folders;
std::vector<String> tracks;
String curFolder = "/";
String nowTitle = "";
volatile int curTrack = -1;
volatile bool playing = false;
volatile bool paused = false;
volatile bool loadReq = false;
volatile int vol = 50;  // 0..100

// ---------- Audio ring buffer (stereo frames packed in uint32) ----------
const uint32_t RB = 8192;
uint32_t ringBuf[RB];
volatile uint32_t wr = 0, rd = 0;
float resPos = 0;

inline int16_t scaleVol(int16_t s) {
  int v = vol;
  return (int16_t)(((int32_t)s * v * v) / 10000);
}

// Called by the Bluetooth stack to get audio
int32_t getFrames(Frame* f, int32_t n) {
  int32_t i = 0;
  if (playing && !paused) {
    while (i < n && rd != wr) {
      uint32_t v = ringBuf[rd % RB];
      f[i].channel1 = scaleVol((int16_t)(v & 0xFFFF));
      f[i].channel2 = scaleVol((int16_t)(v >> 16));
      rd++;
      i++;
    }
  }
  for (; i < n; i++) {
    f[i].channel1 = 0;
    f[i].channel2 = 0;
  }
  return n;
}

// Called by the MP3 decoder with decoded PCM
void pcmCb(MP3FrameInfo& info, short* pcm, size_t len, void*) {
  int ch = info.nChans < 1 ? 1 : info.nChans;
  int frames = len / ch;
  float step = (info.samprate > 0 ? info.samprate : 44100) / 44100.0f;
  while (resPos < frames) {
    int i = (int)resPos;
    int16_t l = pcm[i * ch];
    int16_t r = ch > 1 ? pcm[i * ch + 1] : l;
    while (RB - (wr - rd) == 0) {
      if (loadReq || !playing) return;
      vTaskDelay(1);
    }
    ringBuf[wr % RB] = (uint16_t)l | ((uint32_t)(uint16_t)r << 16);
    wr++;
    resPos += step;
  }
  resPos -= frames;
}

// ---------- SD helpers ----------
String cleanName(String n) {
  if (n.startsWith("/")) n.remove(0, 1);
  return n;
}

void scanFolders() {
  if (!sdOK) return;
  xSemaphoreTake(sdMutex, portMAX_DELAY);
  folders.clear();
  folders.push_back("/");
  File root = SD.open("/");
  if (root) {
    File e = root.openNextFile();
    while (e) {
      if (e.isDirectory()) {
        String n = cleanName(e.name());
        if (!n.startsWith(".") && n != "System Volume Information") folders.push_back(n);
      }
      e.close();
      e = root.openNextFile();
    }
    root.close();
  }
  if (folders.size() > 2) std::sort(folders.begin() + 1, folders.end());
  xSemaphoreGive(sdMutex);
}

String trackPath(int i) {
  String base = (curFolder == "/") ? "" : "/" + curFolder;
  return base + "/" + tracks[i];
}

void requestTrack(int i) {
  curTrack = i;
  paused = false;
  playing = true;
  loadReq = true;
}

void playFolder(String name) {
  if (!sdOK) return;
  xSemaphoreTake(sdMutex, portMAX_DELAY);
  curFolder = name;
  tracks.clear();
  File d = SD.open(name == "/" ? "/" : "/" + name);
  if (d) {
    File e = d.openNextFile();
    while (e && tracks.size() < 500) {
      if (!e.isDirectory()) {
        String n = cleanName(e.name());
        int slash = n.lastIndexOf('/');
        if (slash >= 0) n = n.substring(slash + 1);
        String l = n;
        l.toLowerCase();
        if (!n.startsWith(".") && l.endsWith(".mp3")) tracks.push_back(n);
      }
      e.close();
      e = d.openNextFile();
    }
    d.close();
  }
  std::sort(tracks.begin(), tracks.end());
  xSemaphoreGive(sdMutex);
  if (tracks.empty()) {
    playing = false;
    curTrack = -1;
    nowTitle = "";
  } else {
    requestTrack(0);
  }
}

void nextTrack(int d) {
  if (tracks.empty()) return;
  int n = tracks.size();
  requestTrack(((curTrack + d) % n + n) % n);
}

void togglePause() {
  if (tracks.empty()) return;
  if (!playing) requestTrack(curTrack < 0 ? 0 : curTrack);
  else paused = !paused;
}

void changeVol(int d) {
  int v = vol + d;
  if (v < 0) v = 0;
  if (v > 100) v = 100;
  vol = v;
}

// ---------- Player task (reads SD, decodes MP3) ----------
void playerTask(void*) {
  File f;
  static uint8_t buf[512];
  for (;;) {
    if (loadReq) {
      loadReq = false;
      xSemaphoreTake(sdMutex, portMAX_DELAY);
      if (f) f.close();
      if (curTrack >= 0 && curTrack < (int)tracks.size()) {
        nowTitle = tracks[curTrack];
        f = SD.open(trackPath(curTrack));
        if (f) {
          uint8_t h[10];
          if (f.read(h, 10) == 10 && h[0] == 'I' && h[1] == 'D' && h[2] == '3') {
            uint32_t sz = ((uint32_t)h[6] << 21) | ((uint32_t)h[7] << 14) | ((uint32_t)h[8] << 7) | h[9];
            f.seek(10 + sz);
          } else {
            f.seek(0);
          }
        }
      }
      xSemaphoreGive(sdMutex);
      wr = rd;
      resPos = 0;
      mp3.end();
      mp3.begin();
    }
    if (!playing || paused || !f) {
      vTaskDelay(pdMS_TO_TICKS(20));
      continue;
    }
    if (RB - (wr - rd) < 3600) {
      vTaskDelay(pdMS_TO_TICKS(5));
      continue;
    }
    xSemaphoreTake(sdMutex, portMAX_DELAY);
    int n = f.read(buf, sizeof(buf));
    xSemaphoreGive(sdMutex);
    if (n <= 0) {
      f.close();
      if (!tracks.empty()) {
        curTrack = (curTrack + 1) % tracks.size();
        loadReq = true;
      } else {
        playing = false;
      }
      continue;
    }
    mp3.write(buf, n);
  }
}

// ---------- Touch (software SPI, because SD uses the hardware bus) ----------
uint16_t xptRead(uint8_t cmd) {
  digitalWrite(T_CS, LOW);
  for (int i = 7; i >= 0; i--) {
    digitalWrite(T_MOSI, (cmd >> i) & 1);
    digitalWrite(T_CLK, HIGH);
    digitalWrite(T_CLK, LOW);
  }
  uint16_t v = 0;
  for (int i = 0; i < 16; i++) {
    digitalWrite(T_CLK, HIGH);
    digitalWrite(T_CLK, LOW);
    v = (v << 1) | digitalRead(T_MISO);
  }
  digitalWrite(T_CS, HIGH);
  return (v >> 3) & 0x0FFF;
}

bool readTouch(int& x, int& y) {
  if (digitalRead(T_IRQ)) return false;
  uint32_t sa = 0, sb = 0;
  const int N = 4;
  for (int i = 0; i < N; i++) {
    sa += xptRead(0xD0);
    sb += xptRead(0x90);
  }
  int a = sa / N, b = sb / N;
  if (TOUCH_DEBUG) Serial.printf("raw X=%d Y=%d\n", a, b);
  if (TOUCH_SWAP_XY) { int t = a; a = b; b = t; }
  x = map(a, TX_MIN, TX_MAX, 0, 319);
  y = map(b, TY_MIN, TY_MAX, 0, 239);
  x = constrain(x, 0, 319);
  y = constrain(y, 0, 239);
  if (TOUCH_INV_X) x = 319 - x;
  if (TOUCH_INV_Y) y = 239 - y;
  return true;
}

// ---------- Wi-Fi helpers ----------
bool wifiOK() { return WiFi.status() == WL_CONNECTED; }

std::vector<String> wifiNames;
std::vector<uint8_t> wifiOpen;

void connectWifi() {
  prefs.putString("ssid", wifiSsid);
  prefs.putString("pass", wifiPass);
  WiFi.disconnect();
  delay(100);
  WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
}

void applyTz() {
  setenv("TZ", TZS[tzIdx].posix, 1);
  tzset();
}

// ---------- UI state ----------
enum Screen { S_FOLDERS, S_PLAYER, S_CLOCK, S_SETUP, S_WIFI_LIST, S_TZ_LIST, S_BT_LIST, S_KEYBOARD };
Screen screen = S_FOLDERS;
bool dirty = true;
int page = 0;
bool btConfirm = false;
const uint16_t BG = 0xFFDF, INK = 0x0861, GREY = 0x5AEB, PILL = 0xEF5D, CARD = 0xF79E, BLUE = 0x229A, ACTION = 0x3C1E;
const int TOP = 40;  // height of the top bar
const int ROWS = 5;
const int brightLevels[3] = {200, 90, 25};
int brightIdx = 0;
String lastTimeStr = "";

// keyboard
String kbText, kbTitle, kbSsid;
int kbLayer = 0;  // 0 lower, 1 upper, 2 symbols
const char* KB[3][4] = {
  {"1234567890", "qwertyuiop", "asdfghjkl\b", "zxcvbnm.-_"},
  {"1234567890", "QWERTYUIOP", "ASDFGHJKL\b", "ZXCVBNM.-_"},
  {"1234567890", "!@#$%^&*()", "-_=+[]};:\b", "/\\|~`'\"<>{"}
};

String clip(String s, int maxc) {
  return (int)s.length() > maxc ? s.substring(0, maxc - 2) + ".." : s;
}

void btn(int x, int y, int w, int h, const char* label, uint16_t col, const lgfx::IFont* font = &fonts::FreeSans12pt7b) {
  tft.fillRoundRect(x, y, w, h, w > 40 ? h / 2 : 8, col);
  tft.setFont(font);
  tft.setTextColor((col == ACTION || col == INK) ? TFT_WHITE : INK, col);
  tft.drawCenterString(label, x + w / 2, y + (h - tft.fontHeight()) / 2);
}

// ---------- Generic list (folders, Wi-Fi, timezones, Bluetooth) ----------
int listCount() {
  if (screen == S_FOLDERS) return folders.size();
  if (screen == S_WIFI_LIST) return wifiNames.size();
  if (screen == S_TZ_LIST) return TZN;
  if (screen == S_BT_LIST) return btCount;
  return 0;
}

String listItem(int i) {
  if (screen == S_FOLDERS) return folders[i] == "/" ? "[ SD root ]" : folders[i];
  if (screen == S_WIFI_LIST) return wifiNames[i] + (wifiOpen[i] ? "  (open)" : "");
  if (screen == S_TZ_LIST) return TZS[i].label;
  if (screen == S_BT_LIST) return String(btNames[i]);
  return "";
}

void drawList() {
  tft.fillRect(0, TOP, 320, 200, BG);
  int total = listCount();
  if (total == 0) {
    const char* a; const char* b = "";
    if (screen == S_FOLDERS) a = sdOK ? "No folders found" : "SD card not found";
    else if (screen == S_WIFI_LIST) { a = "No networks found"; b = "Tap Scan to retry"; }
    else { a = "Searching headphones..."; b = "Put them in pairing mode"; }
    tft.setFont(&fonts::FreeSans12pt7b);
    tft.setTextColor(INK, BG);
    tft.drawString(a, 16, TOP + 60);
    tft.setFont(&fonts::FreeSans9pt7b);
    tft.setTextColor(GREY, BG);
    tft.drawString(b, 16, TOP + 100);
    return;
  }
  for (int r = 0; r < ROWS; r++) {
    int idx = page * ROWS + r;
    if (idx >= total) break;
    bool sel = (screen == S_TZ_LIST && idx == tzIdx);
    uint16_t col = sel ? PILL : BG;
    int y = TOP + r * 40;
    tft.fillRoundRect(6, y + 2, 308, 36, 18, col);
    tft.fillCircle(23, y + 20, 5, sel ? BLUE : ACTION);
    tft.setFont(&fonts::FreeSans12pt7b);
    tft.setTextColor(GREY, col);
    tft.drawString(clip(listItem(idx), 20).c_str(), 40, y + 7);
  }
}

// ---------- Setup menu ----------
void drawSetup() {
  tft.fillRect(0, TOP, 320, 200, BG);
  const char* labels[3] = {"Wi-Fi", "Bluetooth headphones", "Timezone"};
  String vals[3] = {wifiSsid.length() ? wifiSsid : String("Not set"), btName.length() ? btName : String("Not set"),
                    String(TZS[tzIdx].label)};
  for (int r = 0; r < 3; r++) {
    int y = TOP + r * 52;
    tft.fillRoundRect(6, y + 2, 308, 48, 16, CARD);
    tft.setFont(&fonts::Font2);
    tft.setTextColor(GREY, CARD);
    tft.drawString(labels[r], 18, y + 6);
    tft.setFont(&fonts::FreeSans9pt7b);
    bool warn = (r == 1 && btConfirm);
    tft.setTextColor(warn ? BLUE : INK, CARD);
    tft.drawString(warn ? "Tap again to restart + scan" : clip(vals[r], 26).c_str(), 18, y + 24);
  }
  tft.setFont(&fonts::Font2);
  tft.setTextColor(GREY, BG);
  String w;
  if (wifiOK()) w = "Wi-Fi connected  " + WiFi.localIP().toString();
  else if (wifiSsid.length()) w = "Wi-Fi: connecting... (wrong password?)";
  else w = "Wi-Fi: not set";
  tft.drawString(w.c_str(), 16, TOP + 160);
  tft.drawString(a2dp.is_connected() ? "Headphones: connected" : "Headphones: searching...", 16, TOP + 178);
}

// ---------- Player screen ----------
void drawPlayer() {
  tft.fillRect(0, TOP, 320, 200, BG);
  tft.setFont(&fonts::FreeSans9pt7b);
  tft.setTextColor(BLUE, BG);
  tft.drawString(clip(curFolder == "/" ? "SD root" : curFolder, 28).c_str(), 16, TOP + 8);
  tft.setFont(&fonts::FreeSans12pt7b);
  tft.setTextColor(INK, BG);
  tft.drawString(clip(nowTitle, 22).c_str(), 16, TOP + 40);
  tft.setFont(&fonts::Font2);
  tft.setTextColor(GREY, BG);
  char b[64];
  snprintf(b, sizeof(b), "Track %d/%d   %s", curTrack + 1, (int)tracks.size(),
           a2dp.is_connected() ? "Headphones: on" : "Headphones: searching...");
  tft.drawString(b, 16, TOP + 80);
  btn(5, TOP + 110, 100, 50, (playing && !paused) ? "Pause" : "Play", ACTION);
  btn(110, TOP + 110, 100, 50, "Vol -", PILL);
  btn(215, TOP + 110, 100, 50, "Vol +", PILL);
  tft.fillRoundRect(16, TOP + 178, 288, 8, 4, PILL);
  if (vol > 0) tft.fillRoundRect(16, TOP + 178, max(8, (288 * vol) / 100), 8, 4, ACTION);
}

// ---------- Clock screen ----------
void updateClock(bool force) {
  struct tm t;
  String s, d, ip;
  if (getLocalTime(&t, 0)) {
    char b[16];
    snprintf(b, sizeof(b), "%02d:%02d:%02d", t.tm_hour, t.tm_min, t.tm_sec);
    s = b;
    snprintf(b, sizeof(b), "%02d/%02d/%04d", t.tm_mday, t.tm_mon + 1, t.tm_year + 1900);
    d = b;
  } else {
    s = "--:--:--";
    if (!wifiSsid.length()) d = "Set Wi-Fi in Setup";
    else d = wifiOK() ? "syncing time..." : "waiting for Wi-Fi...";
  }
  if (!force && s == lastTimeStr) return;
  lastTimeStr = s;
  tft.setFont(&fonts::FreeSans24pt7b);
  tft.setTextSize(1);
  tft.setTextColor(INK, BG);
  tft.setTextPadding(300);
  tft.drawCenterString(s.c_str(), 160, TOP + 40);
  tft.setFont(&fonts::FreeSans12pt7b);
  tft.setTextColor(BLUE, BG);
  tft.setTextPadding(300);
  tft.drawCenterString(d.c_str(), 160, TOP + 115);
  tft.setFont(&fonts::Font2);
  tft.setTextColor(GREY, BG);
  tft.setTextPadding(310);
  ip = wifiOK() ? ("Remote: http://" + WiFi.localIP().toString() + "  or  esp-music.local") : "Wi-Fi: not connected";
  tft.drawCenterString(ip.c_str(), 160, TOP + 165);
  tft.setTextPadding(0);
}

// ---------- Keyboard ----------
void drawKbField() {
  uint16_t fc = PILL;
  tft.fillRect(0, 0, 320, 30, fc);
  tft.setFont(&fonts::Font2);
  tft.setTextColor(BLUE, fc);
  tft.drawString(kbTitle.c_str(), 4, 0);
  tft.setTextColor(INK, fc);
  String t = kbText;
  if (t.length() > 38) t = t.substring(t.length() - 38);
  tft.drawString((t + "_").c_str(), 4, 14);
}

void drawKeyboard() {
  tft.fillScreen(BG);
  drawKbField();
  uint16_t k = PILL;
  for (int r = 0; r < 4; r++) {
    for (int i = 0; i < 10; i++) {
      char c = KB[kbLayer][r][i];
      char s[3];
      if (c == '\b') { s[0] = '<'; s[1] = '-'; s[2] = 0; }
      else { s[0] = c; s[1] = 0; }
      btn(2 + i * 32, 32 + r * 38, 30, 34, s, k);
    }
  }
  btn(2, 188, 60, 48, kbLayer == 1 ? "abc" : "Aa", k);
  btn(66, 188, 60, 48, kbLayer == 2 ? "abc" : "123", k);
  btn(130, 188, 90, 48, "Space", k);
  btn(224, 188, 46, 48, "OK", ACTION);
  btn(274, 188, 44, 48, "X", INK);
}

void kbTap(int x, int y) {
  if (y >= 32 && y < 184) {
    int r = (y - 32) / 38;
    if ((y - 32) % 38 >= 34) return;
    if (x < 2) return;
    int i = (x - 2) / 32;
    if (i > 9 || (x - 2) % 32 >= 30) return;
    char c = KB[kbLayer][r][i];
    if (c == '\b') {
      if (kbText.length()) kbText.remove(kbText.length() - 1);
    } else if (kbText.length() < 63) {
      kbText += c;
    }
    drawKbField();
    return;
  }
  if (y >= 188) {
    if (x < 64) { kbLayer = (kbLayer == 1) ? 0 : 1; dirty = true; }
    else if (x < 128) { kbLayer = (kbLayer == 2) ? 0 : 2; dirty = true; }
    else if (x < 222) { if (kbText.length() < 63) kbText += ' '; drawKbField(); }
    else if (x < 272) {
      wifiSsid = kbSsid;
      wifiPass = kbText;
      connectWifi();
      kbLayer = 0;
      screen = S_SETUP;
      dirty = true;
    } else {
      kbLayer = 0;
      screen = S_WIFI_LIST;
      dirty = true;
    }
  }
}

// ---------- Wi-Fi scan ----------
void scanWifi() {
  tft.fillRect(0, TOP, 320, 200, BG);
  tft.setFont(&fonts::FreeSans12pt7b);
  tft.setTextColor(INK, BG);
  tft.drawCenterString("Scanning Wi-Fi...", 160, TOP + 90);
  int n = WiFi.scanNetworks();
  wifiNames.clear();
  wifiOpen.clear();
  for (int i = 0; i < n; i++) {
    String s = WiFi.SSID(i);
    if (!s.length()) continue;
    bool dup = false;
    for (size_t j = 0; j < wifiNames.size(); j++)
      if (wifiNames[j] == s) { dup = true; break; }
    if (dup) continue;
    wifiNames.push_back(s);
    wifiOpen.push_back(WiFi.encryptionType(i) == WIFI_AUTH_OPEN ? 1 : 0);
  }
  WiFi.scanDelete();
}

// ---------- Drawing / navigation ----------
void drawNav() {
  bool sub = (screen == S_WIFI_LIST || screen == S_TZ_LIST || screen == S_BT_LIST);
  const char* L[5] = {"Music", "Clock", "Setup", "<", ">"};
  if (sub) {
    L[0] = (screen == S_BT_LIST && !btName.length()) ? "" : "Back";
    L[1] = (screen == S_TZ_LIST) ? "" : (screen == S_BT_LIST ? "Clear" : "Scan");
    L[2] = "";
  }
  tft.fillRect(0, 0, 320, TOP, BG);
  if (!sub) tft.fillRoundRect(2, 3, 188, 34, 17, PILL);
  for (int i = 0; i < 5; i++) {
    if (!L[i][0]) continue;
    bool act = !sub && ((i == 0 && (screen == S_FOLDERS || screen == S_PLAYER)) || (i == 1 && screen == S_CLOCK) ||
                        (i == 2 && screen == S_SETUP));
    if (i >= 3) btn(i * 64 + 14, 3, 36, 34, L[i], PILL, &fonts::FreeSans9pt7b);
    else if (sub) btn(2 + i * 64, 3, 60, 34, L[i], PILL, &fonts::FreeSans9pt7b);
    else {
      uint16_t col = act ? TFT_WHITE : PILL;
      tft.fillRoundRect(5 + i * 62, 6, 58, 28, 14, col);
      tft.setFont(&fonts::FreeSans9pt7b);
      tft.setTextColor(act ? INK : BLUE, col);
      tft.drawCenterString(L[i], 34 + i * 62, 10);
    }
  }
}

void drawScreen() {
  if (screen == S_KEYBOARD) { drawKeyboard(); return; }
  if (screen == S_PLAYER) drawPlayer();
  else if (screen == S_SETUP) drawSetup();
  else if (screen == S_CLOCK) {
    tft.fillRect(0, TOP, 320, 200, BG);
    updateClock(true);
  } else drawList();
  drawNav();
}

void restartInto(bool scan) {
  prefs.putBool("scan", scan);
  tft.fillScreen(BG);
  tft.setFont(&fonts::FreeSans12pt7b);
  tft.setTextColor(INK, BG);
  tft.drawCenterString("Restarting...", 160, 100);
  delay(400);
  ESP.restart();
}

void handleNav(int b) {
  bool sub = (screen == S_WIFI_LIST || screen == S_TZ_LIST || screen == S_BT_LIST);
  if (sub) {
    if (b == 0) {
      if (screen == S_BT_LIST) { if (btName.length()) restartInto(false); }
      else screen = S_SETUP;
    } else if (b == 1) {
      if (screen == S_WIFI_LIST) { scanWifi(); page = 0; }
      else if (screen == S_BT_LIST) { btCount = 0; page = 0; }
    } else if (b == 3) {
      if (page > 0) page--;
    } else if (b == 4) {
      if ((page + 1) * ROWS < listCount()) page++;
    }
    return;
  }
  btConfirm = false;
  if (b == 0) {
    if (screen == S_PLAYER || tracks.empty()) {
      scanFolders();
      page = 0;
      screen = S_FOLDERS;
    } else {
      screen = S_PLAYER;
    }
  } else if (b == 1) {
    screen = S_CLOCK;
  } else if (b == 2) {
    screen = S_SETUP;
  } else if (b == 3) {
    if (screen == S_FOLDERS) { if (page > 0) page--; }
    else if (screen == S_PLAYER) nextTrack(-1);
  } else if (b == 4) {
    if (screen == S_FOLDERS) { if ((page + 1) * ROWS < (int)folders.size()) page++; }
    else if (screen == S_PLAYER) nextTrack(1);
  }
}

void onTap(int x, int y) {
  if (TOUCH_DEBUG) tft.fillCircle(x, y, 4, TFT_RED);
  if (screen == S_KEYBOARD) { kbTap(x, y); return; }
  if (y < TOP) {
    handleNav(x / 64);
    dirty = true;
    return;
  }
  y -= TOP;
  if (screen == S_FOLDERS) {
    int idx = page * ROWS + y / 40;
    if (idx < (int)folders.size()) {
      playFolder(folders[idx]);
      screen = S_PLAYER;
      dirty = true;
    }
  } else if (screen == S_PLAYER) {
    if (y >= 110 && y < 160) {
      if (x < 107) togglePause();
      else if (x < 212) changeVol(-10);
      else changeVol(10);
    }
  } else if (screen == S_CLOCK) {
    brightIdx = (brightIdx + 1) % 3;
    tft.setBrightness(brightLevels[brightIdx]);
  } else if (screen == S_SETUP) {
    int r = y / 52;
    if (r == 0) {
      scanWifi();
      page = 0;
      screen = S_WIFI_LIST;
    } else if (r == 1) {
      if (!btConfirm) btConfirm = true;
      else restartInto(true);
    } else if (r == 2) {
      page = tzIdx / ROWS;
      screen = S_TZ_LIST;
    }
    if (r != 1) btConfirm = false;
    dirty = true;
  } else if (screen == S_WIFI_LIST) {
    int idx = page * ROWS + y / 40;
    if (idx < (int)wifiNames.size()) {
      if (wifiOpen[idx]) {
        wifiSsid = wifiNames[idx];
        wifiPass = "";
        connectWifi();
        screen = S_SETUP;
      } else {
        kbSsid = wifiNames[idx];
        kbText = "";
        kbLayer = 0;
        kbTitle = "Password for " + clip(kbSsid, 24);
        screen = S_KEYBOARD;
      }
      dirty = true;
    }
  } else if (screen == S_TZ_LIST) {
    int idx = page * ROWS + y / 40;
    if (idx < TZN) {
      tzIdx = idx;
      prefs.putInt("tz", tzIdx);
      applyTz();
      lastTimeStr = "";
      screen = S_SETUP;
      dirty = true;
    }
  } else if (screen == S_BT_LIST) {
    int idx = page * ROWS + y / 40;
    if (idx < btCount) {
      prefs.putString("bt", String(btNames[idx]));
      restartInto(false);
    }
  }
}

// ---------- Web remote ----------
const char PAGE[] PROGMEM = R"HTML(<!doctype html><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1"><title>ESP Music</title>
<style>body{font-family:system-ui,sans-serif;background:#fcfcfc;color:#0d0d0d;margin:0;padding:24px 20px 140px}
h2{font-weight:400;font-size:28px}h2 span,#bt{color:#2452d6}#bt{font-size:14px}
button{border:0;background:none;color:#5d5d5d;font:18px system-ui,sans-serif;cursor:pointer}
.f{display:block;width:100%;text-align:left;padding:16px 4px}.f:before{content:"\266B";margin-right:18px;color:#3a83f7}
#bar{position:fixed;left:12px;right:12px;bottom:16px;background:#fff;border-radius:36px;box-shadow:0 2px 24px #0002;padding:12px}
#np{text-align:center;color:#888;margin-bottom:8px;overflow:hidden;white-space:nowrap;text-overflow:ellipsis}
#bar div+div{display:flex;justify-content:space-around;align-items:center}
.go{background:#3a83f7;color:#fff;width:56px;height:56px;border-radius:50%}</style>
<div id=bt></div><h2>What&rsquo;s next, <span>Battletron</span>?</h2><div id=fl></div>
<div id=bar><div id=np>-</div><div><button onclick="c('voldown')">Vol &minus;</button><button onclick="c('prev')">&#9198;&#xFE0E;</button><button class=go onclick="c('pause')">&#9199;&#xFE0E;</button><button onclick="c('next')">&#9197;&#xFE0E;</button><button onclick="c('volup')">Vol +</button></div></div>
<script>
const $=id=>document.getElementById(id);
async function c(x){await fetch('/api/cmd?c='+x);s()}
async function p(f){await fetch('/api/play?folder='+encodeURIComponent(f));s()}
async function s(){try{let j=await (await fetch('/api/state')).json();$('np').textContent=(j.playing?'> ':'|| ')+(j.track||'-')+'  ('+(j.idx+1)+'/'+j.n+')  vol '+j.vol;$('bt').textContent=j.bt?'headphones connected':'headphones searching'}catch(e){}}
async function f(){let a=await (await fetch('/api/folders')).json();$('fl').innerHTML='';a.forEach(n=>{let b=document.createElement('button');b.className='f';b.textContent=(n=='/'?'[SD root]':n);b.onclick=()=>p(n);$('fl').appendChild(b)})}
f();s();setInterval(s,2000);
</script>)HTML";

String jsonEsc(String s) {
  s.replace("\\", "\\\\");
  s.replace("\"", "\\\"");
  return s;
}

void handleRoot() { server.send_P(200, "text/html", PAGE); }

void handleState() {
  String j = "{\"folder\":\"" + jsonEsc(curFolder) + "\",\"track\":\"" + jsonEsc(nowTitle) + "\",\"idx\":" + String((int)curTrack) +
             ",\"n\":" + String((int)tracks.size()) + ",\"playing\":" + ((playing && !paused) ? "true" : "false") +
             ",\"vol\":" + String((int)vol) + ",\"bt\":" + (a2dp.is_connected() ? "true" : "false") + "}";
  server.send(200, "application/json", j);
}

void handleFolders() {
  scanFolders();
  String j = "[";
  for (size_t i = 0; i < folders.size(); i++) {
    if (i) j += ",";
    j += "\"" + jsonEsc(folders[i]) + "\"";
  }
  j += "]";
  server.send(200, "application/json", j);
  if (screen == S_FOLDERS) dirty = true;
}

void handleCmd() {
  String c = server.arg("c");
  if (c == "pause") togglePause();
  else if (c == "next") nextTrack(1);
  else if (c == "prev") nextTrack(-1);
  else if (c == "volup") changeVol(10);
  else if (c == "voldown") changeVol(-10);
  server.send(200, "text/plain", "ok");
}

void handlePlay() {
  playFolder(server.arg("folder"));
  if (screen == S_FOLDERS) screen = S_PLAYER;
  dirty = true;
  server.send(200, "text/plain", "ok");
}

// ---------- Setup / loop ----------
void setup() {
  Serial.begin(115200);
  pinMode(T_CS, OUTPUT);
  pinMode(T_CLK, OUTPUT);
  pinMode(T_MOSI, OUTPUT);
  pinMode(T_MISO, INPUT);
  pinMode(T_IRQ, INPUT);
  digitalWrite(T_CS, HIGH);
  digitalWrite(T_CLK, LOW);

  tft.init();
  tft.setRotation(1);
  tft.setBrightness(brightLevels[0]);
  tft.fillScreen(BG);
  tft.setFont(&fonts::FreeSans12pt7b);
  tft.setTextColor(INK, BG);
  tft.drawCenterString("Starting...", 160, 100);

  prefs.begin("espmusic", false);
  wifiSsid = prefs.getString("ssid", "");
  wifiPass = prefs.getString("pass", "");
  btName = prefs.getString("bt", "");
  tzIdx = prefs.getInt("tz", 0);
  if (tzIdx < 0 || tzIdx >= TZN) tzIdx = 0;
  btScanMode = prefs.getBool("scan", false) || btName.length() == 0;
  applyTz();

  sdMutex = xSemaphoreCreateMutex();
  sdSPI.begin(SD_SCK, SD_MISO, SD_MOSI, SD_CS);
  sdOK = SD.begin(SD_CS, sdSPI, 16000000);
  if (sdOK) scanFolders();

  mp3.setDataCallback(pcmCb);
  mp3.begin();

  a2dp.set_data_callback_in_frames(getFrames);
  if (btScanMode) {
    a2dp.set_ssid_callback(btScanCb);
    a2dp.start("scan");
    screen = S_BT_LIST;
  } else {
    a2dp.set_auto_reconnect(true);
    a2dp.start(btName.c_str());
    WiFi.mode(WIFI_STA);
    if (wifiSsid.length()) WiFi.begin(wifiSsid.c_str(), wifiPass.c_str());
    server.on("/", handleRoot);
    server.on("/api/state", handleState);
    server.on("/api/folders", handleFolders);
    server.on("/api/cmd", handleCmd);
    server.on("/api/play", handlePlay);
  }

  xTaskCreatePinnedToCore(playerTask, "player", 8192, NULL, 2, NULL, 1);
  dirty = true;
}

void loop() {
  static bool wasDown = false;
  static String sig = "";
  static uint32_t lastSigCheck = 0;

  if (!btScanMode) {
    if (!servicesStarted && wifiOK()) {
      servicesStarted = true;
      configTzTime(TZS[tzIdx].posix, "pool.ntp.org", "time.google.com");
      MDNS.begin("esp-music");
      server.begin();
      dirty = true;
    }
    if (servicesStarted && wifiOK()) server.handleClient();
  }

  int tx, ty;
  bool down = readTouch(tx, ty);
  if (down && !wasDown) onTap(tx, ty);
  wasDown = down;

  uint32_t now = millis();
  if (now - lastSigCheck > 300) {
    lastSigCheck = now;
    String s = "";
    if (screen == S_PLAYER) {
      s = String((int)curTrack) + "|" + String((int)playing) + String((int)paused) + "|" + String((int)vol) + "|" +
          String(a2dp.is_connected()) + "|" + curFolder;
    } else if (screen == S_SETUP) {
      s = String((int)WiFi.status()) + "|" + String(a2dp.is_connected());
    } else if (screen == S_BT_LIST) {
      s = String((int)btCount);
    }
    if (s != sig) {
      sig = s;
      if (s.length()) dirty = true;
    }
  }

  if (dirty) {
    dirty = false;
    drawScreen();
  } else if (screen == S_CLOCK) {
    updateClock(false);
  }
  delay(10);
}
