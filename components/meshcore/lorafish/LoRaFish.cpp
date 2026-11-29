// =============================================================================
// LoRaFish.cpp -- LoRaGotchi inside Meck-P4 (CONFIG_MECK_LORAFISH builds)
//
// The pet engine and drawing code below is LoRagotchi-DX's own (originally by
// Robert Rayner / M0YNW, MIT licence, with contributor work retained), as
// carried by Meck Watch's fish build (Meck-Fish), which took it from
// LoRagotchi-DX main (4a7b08c, with its LilyGo T-Watch S3 port) plus the Water
// edition Anglerfish (DrToxic 9b194ca), with a few marked edits for Meck.
//
// Meck-P4 changes from the watch file:
//   - it draws into RGB565 canvases on the P4 (LoRaFishP4.cpp), through the
//     P4View drawing target below, instead of the watch's 128x128 sprite;
//   - the animals and the tank scenery are drawn by LoRaFishAquariumArt.cpp
//     (a 2D side view of DrToxic's LoRagotchi-Aquarium art, MIT);
//   - the pet saves its files on the SD card under /sdcard/meshcore/
//     (the watch used SPIFFS) and prints with printf;
//   - UITask is a small host class (LoRaFishHost) answering the few things
//     the engine asks of Meck: app connected, unread count, battery, toasts.
//
// Everything lives in namespace lfx so LoRaGotchi's DisplayDriver/UIColor
// drawing API doesn't collide with Meck's. The public entry points are at the
// end of the file and declared in LoRaFish.h.
// =============================================================================
#include "sdkconfig.h"

#if CONFIG_MECK_LORAFISH

#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include <sys/stat.h>
#include <time.h>
#include <type_traits>
#include "arduino_compat.h"
#include "target.h"
#include "MeckMesh.h"
#include "LoRaFish.h"
#include "LoRaFishP4.h"
#include "LoRaFishAquariumArt.h"

// LoRaGotchi build options used by its T-Watch S3 builds, always on here
// (except LORAFISH_CARDPUTER_25D: the P4 draws the Aquarium scenery instead).
#define LORAFISH_UI 1
#define LORAFISH_WATCH_TOUCH
#define LORAFISH_TALL_TANK
#define LORAFISH_FISH_WANDER
#define LORAFISH_NO_GNSS_PAGE
#define LORAFISH_P4_AQUARIUM
// LORAGOTCHI_WATER_EDITION comes from LoRaFishMesh.h (Water edition).

// LoRaGotchi's shared helpers (no drawing API of their own).
#include "PetResetConfirmation.h"
#include "AdvertMenu.h"
#include "LoRaFishMenu.h"
#include "LoRaFishHappiness.h"
#include "LoRaFishText.h"
#include "LoRaFishColour.h"
#include "LoRaFishSafeSave.h"
#include "LoRaFishIdentity.h"
#include "LoRaFishLifeArt.h"
#include "LoRaFishMeshWeather.h"
#include "LoRaFishRangeCheck.h"
#include "LoRaFishSpecies.h"
#include "LoRaFishEgg.h"
#include "LoRagotchiChannelStatus.h"
#if LORAGOTCHI_SPECIES_EDITION
#include "LoRaFishWaterSprite.h"
#if LORAGOTCHI_AIR_EDITION
#error "Meck fish builds carry the Water edition only"
#endif
#endif

// The mesh, as the engine calls it (Meck Watch: MyMesh the_mesh).
#define the_mesh (*meck_get_instance())

// The engine's file code is written for ESP32 Arduino (SPIFFS); on the P4 that
// path goes to the SD card through the SPIFFS stand-in below.
#ifndef ESP32
#define ESP32 1
#endif

namespace lfx {

// ---- Small Arduino stand-ins (Meck-P4 has no Arduino core) ------------------
template <class A, class B> static inline typename std::common_type<A, B>::type min(A a, B b) { return a < b ? a : b; }
template <class A, class B> static inline typename std::common_type<A, B>::type max(A a, B b) { return a > b ? a : b; }
// Arduino random(lo, hi): lo <= value < hi.
template <class V, class L, class H> static inline V constrain(V v, L lo, H hi) {
  return v < (V)lo ? (V)lo : (v > (V)hi ? (V)hi : v);
}
static inline long random(long lo, long hi) {
  if (hi <= lo) return lo;
  return lo + (long)(esp_random() % (uint32_t)(hi - lo));
}
static inline long random(long hi) { return random(0, hi); }
static inline void randomSeed(uint32_t) {}   // esp_random() needs no seed

// RTClib's DateTime, only what the engine uses: from a UNIX time, or from the
// build's __DATE__ / __TIME__ (the clock fallback before the mesh sets it).
class DateTime {
  int _y = 1970, _mo = 1, _d = 1, _h = 0, _mi = 0, _s = 0;
public:
  explicit DateTime(uint32_t t) {
    time_t tt = (time_t)t;
    struct tm tm;
    gmtime_r(&tt, &tm);
    _y = tm.tm_year + 1900; _mo = tm.tm_mon + 1; _d = tm.tm_mday;
    _h = tm.tm_hour; _mi = tm.tm_min; _s = tm.tm_sec;
  }
  DateTime(const char* date, const char* time) {   // "Nov 28 2026", "12:34:56"
    static const char months[] = "JanFebMarAprMayJunJulAugSepOctNovDec";
    char m[4] = { date[0], date[1], date[2], 0 };
    const char* f = strstr(months, m);
    _mo = f ? (int)(f - months) / 3 + 1 : 1;
    _d = atoi(date + 4); _y = atoi(date + 7);
    _h = atoi(time); _mi = atoi(time + 3); _s = atoi(time + 6);
  }
  uint32_t unixtime() const {
    // Days from the civil date (no time zone involved).
    const int y = _y - (_mo <= 2), era = (y >= 0 ? y : y - 399) / 400;
    const unsigned yoe = (unsigned)(y - era * 400);
    const unsigned doy = (153 * (_mo + (_mo > 2 ? -3 : 9)) + 2) / 5 + _d - 1;
    const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    const long days = era * 146097L + (long)doe - 719468L;
    return (uint32_t)(days * 86400L + _h * 3600L + _mi * 60L + _s);
  }
  uint8_t hour() const { return (uint8_t)_h; }
  uint8_t minute() const { return (uint8_t)_mi; }
  uint8_t day() const { return (uint8_t)_d; }
  uint8_t month() const { return (uint8_t)_mo; }
  uint16_t year() const { return (uint16_t)_y; }
};

// ---- The pet's files on the SD card (the watch: SPIFFS) ----------------------
// "/lorafish.dat" -> "/sdcard/meshcore/lorafish.dat". Only the calls the engine
// makes: open for reading or writing, read, write, size, seek, close.
#define FILE_READ  "rb"
#define FILE_WRITE "wb"
class File {
  FILE* _fp = nullptr;
public:
  File() {}
  explicit File(FILE* fp) : _fp(fp) {}
  File(const File&) = delete;
  File& operator=(const File&) = delete;
  File(File&& o) : _fp(o._fp) { o._fp = nullptr; }
  File& operator=(File&& o) { if (this != &o) { close(); _fp = o._fp; o._fp = nullptr; } return *this; }
  ~File() { close(); }
  explicit operator bool() const { return _fp != nullptr; }
  size_t read(uint8_t* buf, size_t n) { return _fp ? fread(buf, 1, n, _fp) : 0; }
  size_t read(void* buf, size_t n) { return read((uint8_t*)buf, n); }
  size_t write(const uint8_t* buf, size_t n) { return _fp ? fwrite(buf, 1, n, _fp) : 0; }
  size_t size() {
    if (!_fp) return 0;
    const long at = ftell(_fp);
    fseek(_fp, 0, SEEK_END);
    const long n = ftell(_fp);
    fseek(_fp, at, SEEK_SET);
    return n < 0 ? 0 : (size_t)n;
  }
  bool seek(size_t pos) { return _fp && fseek(_fp, (long)pos, SEEK_SET) == 0; }
  void close() { if (_fp) { fclose(_fp); _fp = nullptr; } }
};
struct LoRaFishSDFS {
  static void fullPath(char* out, size_t n, const char* path) {
    snprintf(out, n, "/sdcard/meshcore%s", path);
  }
  File open(const char* path, const char* mode) {
    char full[96];
    fullPath(full, sizeof(full), path);
    if (mode[0] == 'w') mkdir("/sdcard/meshcore", 0775);   // quiet if it exists
    return File(fopen(full, mode));
  }
  bool exists(const char* path) {
    char full[96];
    fullPath(full, sizeof(full), path);
    struct stat st;
    return stat(full, &st) == 0;
  }
  // For LoRaFishSafeSave (v1.2.0 power-safe pet save).
  bool remove(const char* path) {
    char full[96];
    fullPath(full, sizeof(full), path);
    return ::remove(full) == 0;
  }
  bool rename(const char* from, const char* to) {
    char a[96], b[96];
    fullPath(a, sizeof(a), from);
    fullPath(b, sizeof(b), to);
    return ::rename(a, b) == 0;
  }
};
static LoRaFishSDFS SPIFFS;

// ---- What the engine asks of Meck (the watch: UITask) -------------------------
class UITask {
public:
  bool hasConnection() { return meck_lorafish_app_connected(); }
  int getMsgCount() { return lorafish_host_unread_count(); }
  uint16_t getBattMilliVolts() { return lorafish_host_battery_mv(); }
  bool getGPSState() { return false; }   // no GNSS page on the P4 (LORAFISH_NO_GNSS_PAGE)
  void showAlert(const char* text, int ms) { lorafish_host_toast(text, ms); }
  bool isAlertShowing() { return lorafish_host_toast_showing(); }
};

// ---- LoRaGotchi's drawing API (src/helpers/ui/DisplayDriver.h there) --------
using ColorVal = uint16_t;

class UIColor {
public:
  static ColorVal window_bkg, title_bkg, title_txt, primary_txt, secondary_txt, warning_txt, popup_bkg, popup_txt, corp_blue;
};
// Same starting palette as LoRaGotchi's T-Watch S3 build; the fish theme
// (applyLoRaFishTheme) replaces it at start-up.
ColorVal UIColor::window_bkg = 0x0000;
ColorVal UIColor::title_bkg = 0x001F;
ColorVal UIColor::title_txt = 0xFFFF;
ColorVal UIColor::primary_txt = 0xFFFF;
ColorVal UIColor::secondary_txt = 0xBDF7;
ColorVal UIColor::warning_txt = 0xFD20;
ColorVal UIColor::popup_bkg = 0x001F;
ColorVal UIColor::popup_txt = 0xFFFF;
ColorVal UIColor::corp_blue = 0x001A;

class DisplayDriver {
  int _w, _h;
protected:
  DisplayDriver(int w, int h) { _w = w; _h = h; }
  void setSize(int w, int h) { _w = w; _h = h; }
public:
  virtual ~DisplayDriver() {}
  int width() const { return _w; }
  int height() const { return _h; }
  virtual bool supportsColor() const { return false; }
  virtual bool isOn() = 0;
  virtual void turnOn() = 0;
  virtual void turnOff() = 0;
  virtual void setBrightness(uint8_t brightness) {}
  virtual void clear() = 0;
  virtual void startFrame(ColorVal bkg = UIColor::window_bkg) = 0;
  virtual void setTextSize(int sz) = 0;
  virtual void setColor(ColorVal c) = 0;
  virtual void setCursor(int x, int y) = 0;
  virtual void print(const char* str) = 0;
  virtual void fillRect(int x, int y, int w, int h) = 0;
  virtual void drawRect(int x, int y, int w, int h) = 0;
  virtual void drawXbm(int x, int y, const uint8_t* bits, int w, int h) = 0;
  virtual uint16_t getTextWidth(const char* str) = 0;
  // Meck-P4: draw an animal in the Aquarium style; false = not handled here.
  virtual bool drawCreature(int x, int y, bool right, uint8_t stage, uint16_t species,
                            ColorVal body, ColorVal fins, ColorVal eyes) { return false; }
  // Meck-P4: one small bubble (the watch drew a 2 or 3 pixel square).
  virtual void drawBubble(int x, int y, int size) { drawRect(x, y, size, size); }
  // Meck-P4: the life art drawn smooth (LoRagotchi-DX v1.2.0 egg / memorial);
  // false = not handled here, the caller draws LoRagotchi-DX's pixel art.
  virtual bool drawEgg(int cx, int topY, uint16_t tint, unsigned progress, bool mystery, int hatchPhase) { return false; }
  virtual bool drawMemorial(int cx, int topY, unsigned variant, uint16_t ornament) { return false; }
  // Meck-P4: one mesh-weather glint (LoRagotchi-DX draws a 3x3 plus, big=true, or a dot).
  virtual void drawGlint(int x, int y, bool big) {
    if (big) { fillRect(x-1, y, 3, 1); fillRect(x, y-1, 1, 3); } else fillRect(x, y, 1, 1);
  }
  virtual void drawTextCentered(int mid_x, int y, const char* str) {
    int w = getTextWidth(str);
    setCursor(mid_x - w/2, y);
    print(str);
  }
  virtual void drawTextRightAlign(int x_anch, int y, const char* str) {
    int w = getTextWidth(str);
    setCursor(x_anch - w, y);
    print(str);
  }
  virtual void drawTextLeftAlign(int x_anch, int y, const char* str) {
    setCursor(x_anch, y);
    print(str);
  }
  // As LoRaGotchi's DisplayDriver::drawTextEllipsized.
  virtual void drawTextEllipsized(int x, int y, int max_width, const char* str) {
    char temp_str[256];
    size_t len = strlen(str);
    if (len >= sizeof(temp_str)) len = sizeof(temp_str) - 1;
    memcpy(temp_str, str, len);
    temp_str[len] = 0;
    if (getTextWidth(temp_str) <= max_width) {
      setCursor(x, y);
      print(temp_str);
      return;
    }
    const char* ellipsis;
    int i_width = getTextWidth("i");
    int l_width = getTextWidth("l");
    if (i_width != l_width) {
      ellipsis = "... ";
    } else {
      ellipsis = "...";
    }
    int ellipsis_width = getTextWidth(ellipsis);
    int str_len = strlen(temp_str);
    while (str_len > 0 && getTextWidth(temp_str) > max_width - ellipsis_width) {
      temp_str[--str_len] = 0;
    }
    strcat(temp_str, ellipsis);
    setCursor(x, y);
    print(temp_str);
  }
  virtual void endFrame() = 0;
};

// ---- The P4 drawing target ----------------------------------------------------
// LoRaGotchi draws in small virtual coordinates (128 wide, 64 tall pages,
// with the 6x8 text font). P4View maps them onto an RGB565 canvas
// (LoRaFishP4Surface, set up by LoRaFishP4.cpp) at `scale` panel pixels per
// virtual pixel. Shapes keep their size; positions are mapped:
//   menu view  uniform: px = ox + x*scale, py = oy + y*scale
//   tank view  rows 0-15 stay at the top, rows 49-63 (footer) stay at the
//              bottom, and the swim rows 16-48 are spread over the tank's
//              height in between (portrait fills the tall tank).
// Text is drawn with Meck-P4's Montserrat fonts (LoRaFishP4.cpp), sized to
// the virtual 8-pixel line; widths are reported back in virtual pixels.
class P4View : public DisplayDriver {
  LoRaFishP4Surface* _s = nullptr;
  bool _tank;
  uint16_t _color = 0xFFFF;
  int _cx = 0, _cy = 0, _textSize = 1;
  bool _clearOnStart;
public:
  P4View(bool tank, bool clearOnStart) : DisplayDriver(128, 64), _tank(tank), _clearOnStart(clearOnStart) {}
  void bind(LoRaFishP4Surface* s) {
    _s = s;
    if (s) setSize(s->vw, s->vh);
  }
  bool bound() const { return _s && _s->buf; }
  float scale() const { return _s ? _s->scale : 1.0f; }
  int mapX(int x) const { return _s ? _s->ox + (int)lroundf(x * _s->scale) : x; }
  int mapY(int y) const {
    if (!_s) return y;
    const float s = _s->scale;
    if (!_tank) return _s->oy + (int)lroundf(y * s);
    const int top = _s->oy, bottom = _s->oy + _s->ah;     // tank area, pixels
    if (y < 16) return top + (int)lroundf(y * s);
    if (y >= 49) return bottom - (int)lroundf((64 - y) * s);
    const float a = top + 16 * s, b = bottom - 15 * s;    // swim band
    return (int)lroundf(a + (y - 16) * (b - a) / 33.0f);
  }
  int px(int v) const { return _s ? (int)lroundf(v * _s->scale) : v; }
  bool supportsColor() const override { return true; }
  bool isOn() override { return true; }
  void turnOn() override {}
  void turnOff() override {}
  void clear() override { if (bound()) lorafish_p4_fill(_s, 0, 0, _s->bw, _s->bh, 0x0000); }
  void startFrame(ColorVal bkg = UIColor::window_bkg) override {
    _color = (uint16_t)UIColor::primary_txt;
    _textSize = 1;
    if (_clearOnStart && bound()) lorafish_p4_fill(_s, 0, 0, _s->bw, _s->bh, (uint16_t)bkg);
  }
  void setTextSize(int sz) override { _textSize = sz < 1 ? 1 : sz; }
  void setColor(ColorVal c) override { _color = (uint16_t)c; }
  void setCursor(int x, int y) override { _cx = x; _cy = y; }
  void print(const char* str) override {
    if (!bound() || !str || !str[0]) return;
    lorafish_p4_text(_s, mapX(_cx), mapY(_cy), str, _color, _textSize);
    _cx += getTextWidth(str);
  }
  void fillRect(int x, int y, int w, int h) override {
    if (!bound() || w <= 0 || h <= 0) return;
    lorafish_p4_fill(_s, mapX(x), mapY(y), px(w), px(h), _color);
  }
  void drawRect(int x, int y, int w, int h) override {
    if (!bound() || w <= 0 || h <= 0) return;
    const int X = mapX(x), Y = mapY(y), W = px(w), H = px(h), t = px(1);
    lorafish_p4_fill(_s, X, Y, W, t, _color);
    lorafish_p4_fill(_s, X, Y + H - t, W, t, _color);
    lorafish_p4_fill(_s, X, Y, t, H, _color);
    lorafish_p4_fill(_s, X + W - t, Y, t, H, _color);
  }
  // LoRaGotchi's bitmaps are MSB-first rows; each set bit is one virtual pixel.
  void drawXbm(int x, int y, const uint8_t* bits, int w, int h) override {
    if (!bound() || !bits) return;
    const int X = mapX(x), Y = mapY(y), stride = (w + 7) / 8;
    const float s = _s->scale;
    for (int j = 0; j < h; ++j) {
      const int y0 = Y + (int)lroundf(j * s), y1 = Y + (int)lroundf((j + 1) * s);
      for (int i = 0; i < w; ++i) {
        if (!(bits[j * stride + i / 8] & (0x80 >> (i & 7)))) continue;
        const int x0 = X + (int)lroundf(i * s), x1 = X + (int)lroundf((i + 1) * s);
        lorafish_p4_fill(_s, x0, y0, x1 - x0, y1 - y0, _color);
      }
    }
  }
  uint16_t getTextWidth(const char* str) override {
    if (!_s || !str) return 0;
    const int w = lorafish_p4_text_width(_s, str, _textSize);
    return (uint16_t)((w + (int)_s->scale - 1) / (int)(_s->scale < 1 ? 1 : _s->scale));
  }
  bool drawCreature(int x, int y, bool right, uint8_t stage, uint16_t species,
                    ColorVal body, ColorVal fins, ColorVal eyes) override {
    if (!bound()) return false;
    LoRaFishAquariumArt::Creature c;
    c.species = species; c.stage = stage; c.right = right;
    c.body = body; c.fins = fins; c.eyes = eyes;
    c.unitPx = _s->scale * LoRaFishAquariumArt::kVirtualPerUnit;
    c.timeMs = (uint32_t)millis();
    LoRaFishAquariumArt::drawCreature(_s, mapX(x), mapY(y), c);
    return true;
  }
  // On the aquarium page the egg rests on the sand; elsewhere (the fish screen,
  // the setup prompt) it floats where LoRagotchi-DX draws it.
  bool drawEgg(int cx, int topY, uint16_t tint, unsigned progress, bool mystery, int hatchPhase) override {
    if (!bound()) return false;
    LoRaFishAquariumArt::EggArt e;
    e.r = _s->scale * (_tank ? 10.5f : 9.0f);
    e.tint = tint; e.progress = progress; e.mystery = mystery; e.hatchPhase = hatchPhase;
    e.timeMs = (uint32_t)millis();
    e.shadow = _tank;
    const int base = _tank ? LoRaFishAquariumArt::sandLineY(_s) + px(2) : mapY(topY + 19);
    LoRaFishAquariumArt::drawEgg(_s, mapX(cx), base, e);
    return true;
  }
  bool drawMemorial(int cx, int topY, unsigned variant, uint16_t ornament) override {
    if (!bound()) return false;
    const float height = _s->scale * (_tank ? 32.0f : 25.0f);
    const int base = _tank ? LoRaFishAquariumArt::sandLineY(_s) + px(2) : mapY(topY + 25);
    const int X = mapX(cx);
    const int faceY = LoRaFishAquariumArt::drawMemorial(_s, X, base, height, variant, ornament);
    const int tw = lorafish_p4_text_width(_s, "RIP", 1);
    lorafish_p4_text(_s, X - tw / 2, faceY - (int)(4 * _s->scale), "RIP", 0x2104, 1);
    return true;
  }
  void drawGlint(int x, int y, bool big) override {
    if (!bound()) return;
    LoRaFishAquariumArt::drawGlint(_s, mapX(x), mapY(y), _s->scale * (big ? 2.6f : 1.2f));
  }
  void drawBubble(int x, int y, int size) override {
    if (!bound()) return;
    LoRaFishAquariumArt::drawBubble(_s, mapX(x) + px(size) / 2, mapY(y) + px(size) / 2,
                                    _s->scale * size * 0.75f);
  }
  void endFrame() override {}
};
static P4View menu_display(false, true);    // menus, fish screen (Games > LoRaGotchi)
static P4View tank_display(true, false);    // aquarium home page (scenery drawn first)

// ---- Meck Garmin: a view that records instead of drawing --------------------
// The watch draws the tank and the fish screen itself. This view is passed to
// the same drawing code as the P4's own views and keeps a list of what that
// code asked for: lines of text (position, colour role), the animals (with
// their colours already worked out), the egg and the memorial. Shapes,
// bubbles and glints are not recorded. Sizes follow LoRaGotchi's 6x8 font.
class WatchCapture : public DisplayDriver {
public:
  enum Kind : uint8_t { Text = 1, Creature = 2, Egg = 3, Memorial = 4 };
  struct Item {
    uint8_t kind;
    int16_t x, y;
    uint8_t a;              // text: colour role; creature: right | stage << 1; egg: progress; memorial: variant
    uint16_t b, c, d;       // creature: species, body, fins (eyes in e); egg: tint, mystery, hatch + 1; memorial: ornament
    uint16_t e;
    char text[32];
  };
  static constexpr int kMax = 40;
  Item items[kMax];
  int count = 0;
  WatchCapture() : DisplayDriver(128, 64) {}
  void reset() { count = 0; _color = UIColor::primary_txt; _size = 1; _cx = _cy = 0; _last = -1; }
  bool supportsColor() const override { return true; }
  bool isOn() override { return true; }
  void turnOn() override {}
  void turnOff() override {}
  void clear() override {}
  void startFrame(ColorVal bkg = UIColor::window_bkg) override { (void)bkg; _color = UIColor::primary_txt; _size = 1; }
  void setTextSize(int sz) override { _size = sz < 1 ? 1 : sz; }
  void setColor(ColorVal c) override { _color = c; }
  void setCursor(int x, int y) override { _cx = x; _cy = y; }
  void print(const char* str) override {
    if (!str || !str[0]) return;
    const int w = (int)getTextWidth(str);
    // A print that carries on the previous one on the same line joins it.
    if (_last >= 0 && items[_last].y == _cy && _lastEnd == _cx && items[_last].a == role()) {
      append(items[_last].text, str);
    } else if (count < kMax) {
      Item& it = items[count];
      it = Item{};
      it.kind = Text; it.x = (int16_t)_cx; it.y = (int16_t)_cy; it.a = role();
      append(it.text, str);
      _last = count++;
    }
    _cx += w;
    _lastEnd = _cx;
  }
  void fillRect(int x, int y, int w, int h) override { (void)x; (void)y; (void)w; (void)h; }
  void drawRect(int x, int y, int w, int h) override { (void)x; (void)y; (void)w; (void)h; }
  void drawXbm(int x, int y, const uint8_t* bits, int w, int h) override { (void)x; (void)y; (void)bits; (void)w; (void)h; }
  uint16_t getTextWidth(const char* str) override { return (uint16_t)(str ? strlen(str) * 6 * _size : 0); }
  bool drawCreature(int x, int y, bool right, uint8_t stage, uint16_t species,
                    ColorVal body, ColorVal fins, ColorVal eyes) override {
    if (count >= kMax) return true;
    Item& it = items[count++];
    it = Item{};
    it.kind = Creature; it.x = (int16_t)x; it.y = (int16_t)y;
    it.a = (uint8_t)((right ? 1 : 0) | ((stage & 7) << 1));
    it.b = species; it.c = body; it.d = fins; it.e = eyes;
    _last = -1;
    return true;
  }
  void drawBubble(int x, int y, int size) override { (void)x; (void)y; (void)size; }
  bool drawEgg(int cx, int topY, uint16_t tint, unsigned progress, bool mystery, int hatchPhase) override {
    if (count >= kMax) return true;
    Item& it = items[count++];
    it = Item{};
    it.kind = Egg; it.x = (int16_t)cx; it.y = (int16_t)topY;
    it.a = (uint8_t)(progress > 100 ? 100 : progress);
    it.b = tint; it.c = mystery ? 1 : 0; it.d = (uint16_t)(hatchPhase + 1);
    _last = -1;
    return true;
  }
  bool drawMemorial(int cx, int topY, unsigned variant, uint16_t ornament) override {
    if (count >= kMax) return true;
    Item& it = items[count++];
    it = Item{};
    it.kind = Memorial; it.x = (int16_t)cx; it.y = (int16_t)topY;
    it.a = (uint8_t)variant; it.b = ornament;
    _last = -1;
    return true;
  }
  void drawGlint(int x, int y, bool big) override { (void)x; (void)y; (void)big; }
  void endFrame() override {}
private:
  ColorVal _color = 0xFFFF;
  int _size = 1, _cx = 0, _cy = 0, _last = -1, _lastEnd = 0;
  uint8_t role() const {
    if (_color == UIColor::primary_txt) return 0;
    if (_color == UIColor::secondary_txt) return 1;
    return 2;
  }
  // Add str to dst (31 bytes at most), never cutting a UTF-8 character.
  static void append(char* dst, const char* str) {
    size_t n = strlen(dst);
    for (const char* p = str; *p && n < 31; ) {
      size_t len = 1;
      const unsigned char c = (unsigned char)*p;
      if (c >= 0xF0) len = 4; else if (c >= 0xE0) len = 3; else if (c >= 0xC0) len = 2;
      if (n + len > 31) break;
      memcpy(dst + n, p, len);
      n += len;
      p += len;
    }
    dst[n] = 0;
  }
};
static WatchCapture watch_capture;

// One line of hint text at the foot of the fish screen.
static void drawFooterHint(const char* left, const char* right, ColorVal color) {
  if (!menu_display.bound()) return;
  menu_display.setTextSize(1);
  menu_display.setColor(color);
  const int y = menu_display.height() + 2;   // just below the 64-row page
  menu_display.setCursor(0, y);
  menu_display.print(left);
  menu_display.drawTextRightAlign(menu_display.width(), y, right);
}

// ---- Meck adjustments used by the ported code -------------------------------
// The fish's local time follows Meck's Home offset (whole hours).
static int8_t loRaFishMeckOffsetQuarters() {
  P4NodePrefs* p = meck_get_instance() ? the_mesh.getNodePrefs() : nullptr;
  return p ? (int8_t)(p->utc_offset_hours * 4) : 0;
}
// Meck Garmin (CONFIG_MECK_BLE_GARMIN): true while the watch is showing the
// fish screen (loRaFishSetWatchDriving). The watch leaves out Firmware theme
// (Display row 2), Game rendering (Display row 4) and Range Check (Options).
static bool s_watchDriving = false;
// Display menu rows left out in Meck: screen timeout (0), brightness (1).
static bool loRaFishDisplayOptionHidden(uint8_t row) {
  return row == 0 || row == 1 || (s_watchDriving && (row == 2 || row == 4));
}
// Schedule page fields: Sleep and Wake only (no UTC offset row).
static constexpr uint8_t LORAFISH_TIME_FIELDS = 2;

// ---- Ported from LoRagotchi-DX (examples/companion_radio/ui-new/UITask.cpp) ----
#ifdef LORAFISH_UI
// Pet state, rendering and adoption require the LoRagotchi-enabled MyMesh API.
// Generic MeshCore companion targets still compile this shared translation unit.
static mesh::RTCClock* loRaFishRTC = nullptr;

static const char* loRaFishMeshNodeName = nullptr;
static bool loRaFishNameNotice = false;
static bool loRaFishChannelNotice = false;
static bool loRaFishMonoDisplayNotice = false;
// OLED colour is physical hardware. This persistent panel profile lets colour
// peers render a monochrome visitor faithfully; Blue is the common default.
static uint8_t loRaFishMonoDisplayColour = 0;
static bool loRaFishMonoDisplayColourKnown = false;
static void saveLoRaFishSettings();

static void beginLoRaFishChannelNotice() {
  loRaFishChannelNotice = LoRagotchiChannel::startupResult == LoRagotchiChannel::Result::Full;
}

static bool dismissLoRaFishNotice() {
  // One gesture dismisses one notice, without navigating, saving or sending.
  if (loRaFishChannelNotice) { loRaFishChannelNotice = false; return true; }
  if (loRaFishNameNotice) { loRaFishNameNotice = false; return true; }
  if (loRaFishMonoDisplayNotice) {
    loRaFishMonoDisplayNotice = false;
    loRaFishMonoDisplayColourKnown = true;
    saveLoRaFishSettings();
    return true;
  }
  return false;
}

static void beginLoRaFishNameNotice() {
  loRaFishNameNotice = !LoRaFishText::hasFish(loRaFishMeshNodeName, 32);
}

static const char* loRaFishProtocolName() {
  static char name[16];
  LoRaFishText::protocolName(name, sizeof(name), loRaFishMeshNodeName, 32);
  return name[0] ? name : "LoRaFish";
}

// The pet's own name from /lorafish.id (LoRaFishIdentity.h); "" = none, the header shows the radio name as before.
static char loRaFishIdName[LoRaFishIdentity::kNameMax + 1] = "";

static const char* loRaFishDisplayName() {
  if (loRaFishIdName[0]) {                       // the pet's own name (/lorafish.id)
    static char own[16];                         // same header room as the radio name below
    strncpy(own, loRaFishIdName, sizeof(own) - 1);
    own[sizeof(own) - 1] = 0;
    return own;
  }
  if (!loRaFishMeshNodeName || !loRaFishMeshNodeName[0]) return "LoRaFish";

  // Keep the left header clear of the clock/right-side status on 128px displays.
  static char shortName[16];
  LoRaFishText::display(shortName, sizeof(shortName), loRaFishMeshNodeName, 32);
  return shortName;
}

// ============================================================
// LoRaFish MeshCore Edition v0.3.2 - DisplayDriver compatibility
// MeshCore owns radio + Companion BLE. This pet layer only observes UI events.
// ============================================================
struct LoRaFishStateV1 { // layout shipped before the DX and uptime counters
  uint32_t magic;
  uint32_t ageMinutes;
  uint32_t rfEvents;
  uint32_t messages;
  uint32_t txAcks;
  uint8_t happiness;
  uint8_t evolution;
};

struct LoRaFishState {
  uint32_t magic;
  uint32_t ageMinutes;
  uint32_t rfEvents;
  uint32_t messages;
  uint32_t txAcks;
  uint8_t happiness;
  uint8_t evolution;
  uint32_t dxVisits;
  uint32_t longestUptimeMinutes;
};

static constexpr uint32_t LORAFISH_MAGIC = 0x4C464D32; // "LFM2"
static constexpr uint32_t LORAFISH_MAGIC_V1 = 0x4C464D31; // "LFM1"
static void saveLoRaFish();
static void saveLoRaFishSettings();
static void scheduleLoRaFishPoop();
static LoRaFishState fish = {LORAFISH_MAGIC, 0, 0, 0, 0, 80, 0};
static uint32_t fishLastMinute = 0;
static uint32_t fishLastSave = 0;
static LoRaFishHappiness loRaFishHappiness;
static LoRaFishHappiness lastWrittenLoRaFishHappiness;
static bool haveLastWrittenLoRaFishHappiness = false;
static uint32_t loRaFishHappyLastMs = 0;
static uint32_t loRaFishHappyLastSavedMs = 0;
static constexpr uint32_t LORAFISH_HAPPY_SETTINGS_MAGIC = 0x48415031; // "HAP1"
static void advanceLoRaFishHappiness(uint32_t until);
static void tickLoRaFish();
static unsigned long fishReactionUntil = 0;
static uint8_t fishReaction = 0; // 0 normal, 1 RX, 2 TX/ACK, 3 new contact

static uint8_t loRaFishPage = 0; // 0 aquarium, 1 stats, 2 clock, 3 pairing, 4 DX, 5 options, 6 RF, 7 GNSS, 8 theme, 9 fish, 10 schedule, 11 timeout, 12 display, 13 brightness
static LoRaFishOption loRaFishOption = LoRaFishOption::Advert;
static LoRaFishValuePicker loRaFishValuePicker;
static uint8_t loRaFishDisplayOption = 0;
static uint8_t loRaFishGuessNumber=0;
static uint8_t loRaFishGuessPrevious=0;
static uint8_t loRaFishGuessRounds=0;
static uint8_t loRaFishGuessScore=0;
static bool loRaFishGuessHigher=true;
static bool loRaFishGuessResultShown=false;
static bool loRaFishGuessCorrect=false;
static bool loRaFishGuessComplete=false;
static bool loRaFishSimulationMode = false;
static uint8_t loRaFishTimeField = 0;
static uint8_t loRaFishTimeoutField = 0;
static uint8_t loRaFishSoundField = 0;
// The 8-page line comes first: the host checks in test/ui read the first
// LORAFISH_PAGE_COUNT declaration in this file.
#if !defined(LORAFISH_NO_GNSS_PAGE)
static constexpr uint8_t LORAFISH_PAGE_COUNT = 8;
#else
// LilyGo T-Watch S3: no GNSS receiver, so the GNSS page (7, the last main
// page) is left out, and the GNSS Monitor row is filtered out of Options
// (see loRaFishWatchHidesOption).
static constexpr uint8_t LORAFISH_PAGE_COUNT = 7;
#endif
static constexpr uint8_t LORAFISH_RESET_CONFIRM_PAGE = 17;
static PetResetConfirmation loRaFishResetConfirmation;
static constexpr uint8_t LORAFISH_ADVERT_PAGE = 18;
static AdvertMenu loRaFishAdvertMenu;
static constexpr uint8_t LORAFISH_DX_CONTACT_PAGE = 19;
static int8_t loRaFishRfHistory[48] = {0};
static uint8_t loRaFishRfHistoryCount = 0;
static uint32_t loRaFishRfSeenSeq = 0;
static uint8_t loRaFishTheme = 0;
static uint8_t loRaFishColor = 0;
static uint16_t loRaFishSpecies=LoRaFishSpecies::TropicalFish;
static uint16_t loRaFishEggSpecies=LoRaFishSpecies::TropicalFish;
static uint32_t loRaFishMysterySeed=0;
// LoRagotchi-DX v1.2.0 life art: ART1 stores the Mystery egg choice and the
// immutable art snapshot of a pet that has died (its memorial).
static bool loRaFishMysterySelected=false;
static bool loRaFishMemorialCaptured=false;
static uint32_t loRaFishMemorialKey=0;
static uint8_t loRaFishMemorialBody=0;
static uint8_t loRaFishMemorialScales=0;
static bool loRaFishNeedsPetSetup=false;
static uint8_t loRaFishPetSetupField=0;
static constexpr uint8_t LORAFISH_PET_SETUP_PAGE=20;
// LoRagotchi-DX v1.2.0 Range Check page. Meck-P4 leaves the RF Monitor page
// out, so Range Check opens from the Options list (the RF row, relabelled).
static constexpr uint8_t LORAFISH_RANGE_PAGE=21;
static constexpr uint8_t LORAFISH_MONOCHROME_COLOR = 6;
static constexpr uint8_t LORAFISH_MONOCHROME_RENDER_TINT = 7;
static uint8_t loRaFishScaleColor = 0;
static uint8_t loRaFishEyeColor = 0;
static uint8_t loRaFishColorField = 0;  // Scales, Body, Eyes, then Start fish during setup
static bool loRaFishAppearanceLoaded = false;
static bool loRaFishNeedsAppearanceSetup = false;
static bool loRaFishAdoptionEligible = false;
static bool loRaFishColorDisplay = false;

struct LoRaFishAppearance {
  uint8_t scales;
  uint8_t body;
  uint8_t eyes;
};
struct LoRaFishTravelAnimation {
  bool pending=false;
  bool active=false;
  bool entering=false;
  uint16_t species=0;
  uint8_t stage=2;
  LoRaFishAppearance appearance={0,0,0};
  unsigned long started=0;
  int startX=0;
  int endX=0;
  int y=38;
};
static constexpr unsigned long LORAFISH_TRAVEL_ANIMATION_MS = 1000UL;
static LoRaFishTravelAnimation loRaFishHomeTravelAnimation;
static LoRaFishTravelAnimation loRaFishGuestTravelAnimation;
static bool loRaFishTravelStateInitialized=false;
static bool loRaFishReturnNavigationHandled=false;
static bool loRaFishLastHomeAway=false;
static bool loRaFishLastGuestPresent=false;
static uint8_t loRaFishLastGuestStage=2;
static uint16_t loRaFishLastGuestSpecies=0;
static LoRaFishAppearance loRaFishLastGuestAppearance={0,0,0};
static uint16_t loRaFishGeneration = 1;
static bool loRaFishPendingEgg = false;
static LoRaFishAppearance loRaFishEggAppearance = {0,0,0};
static int8_t loRaFishMemorialEggSide = 0;

struct LoRaFishThemePalette {
  const char* name;
  ColorVal background;
  ColorVal titleBackground;
  ColorVal titleText;
  ColorVal primaryText;
  ColorVal secondaryText;
  ColorVal warningText;
  ColorVal popupBackground;
  ColorVal popupText;
  ColorVal accent;
};

static const LoRaFishThemePalette loRaFishThemes[] = {
  {"Midnight", 0x0861, 0x1193, 0xFFFF, 0xEF7D, 0x9CF3, 0xFFE0, 0x1082, 0xFFFF, 0x07FF},
  {"Paper",    0xFFFF, 0x001F, 0xFFFF, 0x0000, 0x7BEF, 0xF800, 0xCE79, 0x0000, 0x041F},
  {"Lagoon",   0x0128, 0x03B0, 0xFFFF, 0xDFFF, 0x7DDF, 0xFEA0, 0x032A, 0xFFFF, 0x4DFF},
  {"Sunset",   0x3006, 0xA205, 0xFFFF, 0xFFF1, 0xFD20, 0xF800, 0x5805, 0xFFFF, 0xF9A6},
};
static constexpr uint8_t LORAFISH_COLOR_THEME_COUNT = sizeof(loRaFishThemes) / sizeof(loRaFishThemes[0]);
static const char* loRaFishColorNames[] = {"Coral", "Tangerine", "Gold", "Mint", "Lagoon", "Orchid", "Mono"};
static const char* loRaFishMonoDisplayColourNames[] = {"Blue OLED", "White OLED", "Yellow/Blue OLED"};
static constexpr uint8_t LORAFISH_MONO_DISPLAY_COLOUR_COUNT = 3;
// Blue and yellow/blue SSD1306 panels emit cyan where the fish lives (bottom 3/4).
static constexpr uint16_t loRaFishMonoDisplayTints[] = {0x03B0, 0xFFFF, 0x03B0};
static uint16_t loRaFishMonoDisplayTint() {
  return loRaFishMonoDisplayTints[min(loRaFishMonoDisplayColour,
                                      (uint8_t)(LORAFISH_MONO_DISPLAY_COLOUR_COUNT - 1))];
}
static const ColorVal loRaFishColors[] = {0xF986, 0xFC00, 0xFFE0, 0x07E0, 0x07FF, 0xF81F};
static constexpr uint8_t LORAFISH_FISH_COLOR_COUNT = sizeof(loRaFishColors) / sizeof(loRaFishColors[0]);
static constexpr uint8_t LORAFISH_COLOR_ALLELE_COUNT = LORAFISH_FISH_COLOR_COUNT + 1;

static uint8_t loRaFishThemeCount() {
  return loRaFishColorDisplay ? LORAFISH_COLOR_THEME_COUNT : 2;
}

static void applyLoRaFishTheme() {
  const LoRaFishThemePalette& theme=loRaFishThemes[loRaFishTheme % loRaFishThemeCount()];
  if (!loRaFishColorDisplay) {
    const bool light=(loRaFishTheme == 1);
    const ColorVal background=light ? 1 : 0;
    const ColorVal foreground=light ? 0 : 1;
    UIColor::window_bkg=background;
    UIColor::title_bkg=background;
    UIColor::title_txt=foreground;
    UIColor::primary_txt=foreground;
    UIColor::secondary_txt=foreground;
    UIColor::warning_txt=foreground;
    UIColor::popup_bkg=background;
    UIColor::popup_txt=foreground;
    UIColor::corp_blue=foreground;
    return;
  }
  UIColor::window_bkg=theme.background;
  UIColor::title_bkg=theme.titleBackground;
  UIColor::title_txt=theme.titleText;
  UIColor::primary_txt=theme.primaryText;
  UIColor::secondary_txt=theme.secondaryText;
  UIColor::warning_txt=theme.warningText;
  UIColor::popup_bkg=theme.popupBackground;
  UIColor::popup_txt=theme.popupText;
  UIColor::corp_blue=theme.accent;
}

static ColorVal loRaFishColorValue(uint8_t color) {
  if (color==0xFF) return 0xFFFF;
  if (color==LORAFISH_MONOCHROME_RENDER_TINT && loRaFishColorDisplay)
    return loragotchiDXGuest.monoPixelTint;
  return loRaFishColorDisplay && LoRaFishColour::valid(color) && color != 6
      ? LoRaFishColour::rgb565(color) : UIColor::primary_txt;
}

static LoRaFishAppearance loRaFishLocalAppearance() {
  return {loRaFishScaleColor,loRaFishColor,loRaFishEyeColor};
}
#ifdef LORAFISH_UI
static bool loRaFishAppearanceHasColor(const LoRaFishAppearance& appearance) {
  return appearance.scales != 6 || appearance.body != 6 || appearance.eyes != 6;
}
static void loRaFishSyncDXAppearance() {
  const LoRaFishAppearance appearance=loRaFishLocalAppearance();
  loragotchiDXLocalColorCapable=loRaFishColorDisplay;
  loragotchiDXLocalHasColorGenes=loRaFishAppearanceHasColor(appearance);
  loragotchiDXLocalColorIndex=appearance.body;
  loragotchiDXLocalScalesColorIndex=appearance.scales;
  loragotchiDXLocalEyesColorIndex=appearance.eyes;
  loragotchiDXLocalSpecies=loRaFishSpecies;
  loragotchiDXLocalMonoPanel=loRaFishMonoDisplayColour;
  loragotchiDXLocalMonoPixelTint=loRaFishMonoDisplayTint();
}
#endif
static unsigned long loRaFishReturnShakeUntil = 0;

static LoRaFishAppearance loRaFishGuestAppearance() {
  if (!loragotchiDXGuest.colorCapable)
    return {LORAFISH_MONOCHROME_COLOR,LORAFISH_MONOCHROME_COLOR,LORAFISH_MONOCHROME_COLOR};
  return {loragotchiDXGuest.scalesColor,loragotchiDXGuest.color,loragotchiDXGuest.eyesColor};
}

static LoRaFishAppearance loRaFishGuestRenderAppearance() {
  if (loRaFishColorDisplay && !loragotchiDXGuest.colorCapable)
    return {LORAFISH_MONOCHROME_RENDER_TINT,LORAFISH_MONOCHROME_RENDER_TINT,
            LORAFISH_MONOCHROME_RENDER_TINT};
  return loRaFishGuestAppearance();
}

// Lifecycle presentation: egg for first 5 minutes, then normal fish stages.
// At 7 days the pet reaches the end of its life and shows a memorial screen.
static constexpr uint32_t LORAFISH_EGG_MINUTES = 5;
static constexpr uint32_t LORAFISH_LIFESPAN_MINUTES = 7UL*24UL*60UL;
static bool loRaFishHatchMelodyPlayed = false;
static unsigned long loRaFishEvolutionFlashUntil = 0;

// User-selectable screen timeout. 5 means always on.
static uint8_t loRaFishTimeoutAwakeSetting = 0;
static uint8_t loRaFishTimeoutAsleepSetting = 0;
static const uint32_t loRaFishTimeoutValues[] = {15000UL,30000UL,60000UL,120000UL,180000UL,0UL};
static const char* loRaFishTimeoutShortNames[] = {"15s","30s","1m","2m","3m","Always"};
static uint8_t loRaFishBrightnessSetting = 3;
static const uint8_t loRaFishBrightnessValues[] = {64,128,192,255};
static const char* loRaFishBrightnessNames[] = {"25%","50%","75%","100%"};
static uint8_t loRaFishAlwaysOnDimSetting = 0;
static const uint32_t loRaFishAlwaysOnDimValues[] = {15000UL,30000UL,60000UL};
static const char* loRaFishAlwaysOnDimNames[] = {"15s","30s","60s"};
static unsigned long loRaFishLastActivityMs = 0;
static bool loRaFishScreenDimmed = false;
static bool loRaFishBrightnessNeedsApply = false;
static uint8_t loRaFishBuzzerVolume = 4;
static uint8_t loRaFishWakeSound = 0;
static uint8_t loRaFishSleepSound = 0;
static uint8_t loRaFishMessageSound = 1;
static bool loRaFishSoundSleepStateKnown = false;
static bool loRaFishSoundWasSleeping = false;
static const char* loRaFishVolumeNames[] = {"Off","25%","50%","75%","100%"};
static const char* loRaFishWakeSoundNames[] = {"Off","Chirp","Rising","Alarm"};
static const char* loRaFishSleepSoundNames[] = {"Off","Drift","Soft bell"};
static const char* loRaFishMessageSoundNames[] = {"Off","Ping","Double","Arpeggio"};
static const char* loRaFishWakeMelodies[] = {
  "",
  "WakeChirp:d=16,o=6,b=165:c,e,g",
  "WakeRise:d=16,o=6,b=180:g,b,d7,g7",
  "WakeAlarm:d=8,o=6,b=140:d7,a6,d7,a6",
};
static const char* loRaFishSleepMelodies[] = {
  "",
  "SleepDrift:d=8,o=5,b=100:g,e,c4",
  "SleepBell:d=16,o=5,b=110:e,g,c6",
};
static const char* loRaFishMessageMelodies[] = {
  "",
  "MessagePing:d=16,o=6,b=170:e6",
  "MessageDouble:d=16,o=6,b=170:e6,g6",
  "MessageArpeggio:d=16,o=6,b=165:c6,e6,g6",
};
static uint8_t loRaFishSleepHour = 21;
static uint8_t loRaFishWakeHour = 7;
static int8_t loRaFishUtcOffsetQuarters = 0;
static bool loRaFishIsSleeping();
static bool loRaFishTimeoutSleepState = false;
static bool loRaFishTimeoutSleepStateKnown = false;
static uint32_t loRaFishScreenTimeoutMs() {
  const uint8_t setting=loRaFishIsSleeping() ? loRaFishTimeoutAsleepSetting : loRaFishTimeoutAwakeSetting;
  return loRaFishTimeoutValues[min((uint8_t)5,setting)];
}
static uint8_t loRaFishDisplayOptionCount() {
  return 5 + (LORAGOTCHI_SPECIES_EDITION ? 1 : 0);
}
static bool loRaFishCanBreed() {
#ifdef LORAFISH_UI
  return !loRaFishPendingEgg && !loragotchiDXHome.away &&
      !loragotchiDXHome.pending && !loragotchiDXHome.committing &&
      fish.ageMinutes < LORAFISH_LIFESPAN_MINUTES &&
      loragotchiDXGuest.present && loragotchiDXGuestReturn.status == LoRaFishGuestReturn::Idle &&
      fish.evolution>=2 && loragotchiDXGuest.stage>=2;
#else
  return false;
#endif
}
static constexpr bool loRaFishHasSound =
#ifdef PIN_BUZZER
    true;
#else
    false;
#endif
static uint8_t loRaFishOptionCount() {
  return LoRaFishOptions::count(loRaFishHasSound, loRaFishCanBreed(), loragotchiDXGuest.present);
}
static void returnToLoRaFishOptions(LoRaFishOption option) {
  loRaFishPage = 5;
  loRaFishOption = LoRaFishOptions::available(option, loRaFishHasSound, loRaFishCanBreed(), loragotchiDXGuest.present)
      ? option : LoRaFishOption::Advert;
}
static void cancelLoRaFishValue() {
  loRaFishValuePicker.cancel();
  // Standalone pickers return to Display; field pickers return to their field list.
  if (loRaFishPage == 8 || loRaFishPage == 13 || loRaFishPage == 15) loRaFishPage = 12;
}
static void openLoRaFishValue(LoRaFishSetting setting) {
  uint8_t value = 0, count = 0;
  switch (setting) {
    case LoRaFishSetting::Species:
#if LORAGOTCHI_SPECIES_EDITION
      // Mystery egg is the first entry of the list; animals follow it.
      value = loRaFishMysterySelected ? 0 : LoRaFishSpecies::selectionIndex(loRaFishSpecies) + 1;
      count = LoRaFishSpecies::selectableCount + 1;
#endif
      break;
    case LoRaFishSetting::Theme: value = loRaFishTheme; count = loRaFishThemeCount(); break;
    case LoRaFishSetting::Brightness: value = loRaFishBrightnessSetting; count = 4; break;
    case LoRaFishSetting::Rendering: value = loRaFishSimulationMode; count = 2; break;
    case LoRaFishSetting::Scales: value = LoRaFishColour::fallback(loRaFishScaleColor); count = LORAFISH_COLOR_ALLELE_COUNT; break;
    case LoRaFishSetting::Body: value = LoRaFishColour::fallback(loRaFishColor); count = LORAFISH_COLOR_ALLELE_COUNT; break;
    case LoRaFishSetting::Eyes: value = LoRaFishColour::fallback(loRaFishEyeColor); count = LORAFISH_COLOR_ALLELE_COUNT; break;
    case LoRaFishSetting::SleepHour: value = loRaFishSleepHour; count = 24; break;
    case LoRaFishSetting::WakeHour: value = loRaFishWakeHour; count = 24; break;
    case LoRaFishSetting::UtcOffset: value = loRaFishUtcOffsetQuarters + 48; count = 105; break;
    case LoRaFishSetting::TimeoutAwake: value = loRaFishTimeoutAwakeSetting; count = 6; break;
    case LoRaFishSetting::TimeoutAsleep: value = loRaFishTimeoutAsleepSetting; count = 6; break;
    case LoRaFishSetting::DimAfter: value = loRaFishAlwaysOnDimSetting; count = 3; break;
    case LoRaFishSetting::Volume: value = loRaFishBuzzerVolume; count = 5; break;
    case LoRaFishSetting::WakeSound: value = loRaFishWakeSound; count = 4; break;
    case LoRaFishSetting::SleepSound: value = loRaFishSleepSound; count = 3; break;
    case LoRaFishSetting::MessageSound: value = loRaFishMessageSound; count = 4; break;
    case LoRaFishSetting::MonoDisplayColour: value = loRaFishMonoDisplayColour; count = LORAFISH_MONO_DISPLAY_COLOUR_COUNT; break;
  }
  loRaFishValuePicker.open(setting, value, count);
}
static void ensureLoRaFishMysterySeed() {
  if (!loRaFishMysterySeed) {
    loRaFishMysterySeed=((uint32_t)random(0,65536)<<16)|(uint32_t)random(0,65536);
    if (!loRaFishMysterySeed) loRaFishMysterySeed=1;
  }
}
static void chooseLoRaFishMysteryColours() {
  ensureLoRaFishMysterySeed();
  loRaFishScaleColor=LoRaFishSpecies::mysteryColour(loRaFishMysterySeed,0);
  loRaFishColor=LoRaFishSpecies::mysteryColour(loRaFishMysterySeed,1);
  loRaFishEyeColor=LoRaFishSpecies::mysteryColour(loRaFishMysterySeed,2);
  loRaFishSyncDXAppearance(); saveLoRaFishSettings();
}
static void selectLoRaFishValue() {
  uint8_t value;
  if (!loRaFishValuePicker.select(value)) return;
  tickLoRaFish();
  switch (loRaFishValuePicker.key()) {
    case LoRaFishSetting::Species:
#if LORAGOTCHI_SPECIES_EDITION
      loRaFishMysterySelected=(value==0);   // top entry: Mystery egg
      if (loRaFishMysterySelected) { ensureLoRaFishMysterySeed(); loRaFishSpecies=LoRaFishSpecies::mystery(loRaFishMysterySeed); }
      else loRaFishSpecies=LoRaFishSpecies::selectionId(value-1);
#endif
      break;
    case LoRaFishSetting::Theme: loRaFishTheme = value; applyLoRaFishTheme(); break;
    case LoRaFishSetting::Brightness:
      loRaFishBrightnessSetting = value; loRaFishBrightnessNeedsApply = true; break;
    case LoRaFishSetting::Rendering: loRaFishSimulationMode = value; break;
    case LoRaFishSetting::Scales: loRaFishScaleColor = value; break;
    case LoRaFishSetting::Body: loRaFishColor = value; break;
    case LoRaFishSetting::Eyes: loRaFishEyeColor = value; break;
    case LoRaFishSetting::SleepHour: loRaFishSleepHour = value; break;
    case LoRaFishSetting::WakeHour: loRaFishWakeHour = value; break;
    case LoRaFishSetting::UtcOffset: loRaFishUtcOffsetQuarters = int(value) - 48; break;
    case LoRaFishSetting::TimeoutAwake: loRaFishTimeoutAwakeSetting = value; break;
    case LoRaFishSetting::TimeoutAsleep: loRaFishTimeoutAsleepSetting = value; break;
    case LoRaFishSetting::DimAfter: loRaFishAlwaysOnDimSetting = value; break;
    case LoRaFishSetting::Volume: loRaFishBuzzerVolume = value; break;
    case LoRaFishSetting::WakeSound: loRaFishWakeSound = value; break;
    case LoRaFishSetting::SleepSound: loRaFishSleepSound = value; break;
    case LoRaFishSetting::MessageSound: loRaFishMessageSound = value; break;
    case LoRaFishSetting::MonoDisplayColour: loRaFishMonoDisplayColour = value; loRaFishMonoDisplayColourKnown = true; break;
  }
#ifdef LORAFISH_UI
  loRaFishSyncDXAppearance();
#endif
  saveLoRaFishSettings();
  cancelLoRaFishValue();
}
static void applyLoRaFishBrightness(DisplayDriver& display, bool dimmed=false) {
  uint8_t brightness=loRaFishBrightnessValues[min((uint8_t)3,loRaFishBrightnessSetting)];
  if (dimmed) brightness=brightness/4 < 12 ? 12 : brightness/4;
  display.setBrightness(brightness);
}
static void loRaFishRegisterDisplayActivity(DisplayDriver& display) {
  loRaFishLastActivityMs=millis();
  loRaFishScreenDimmed=false;
  applyLoRaFishBrightness(display);
}
static unsigned long loRaFishBootMs = 0;

#define LORAFISH_TIMEOUT_MS() loRaFishScreenTimeoutMs()
// Tamagotchi-style automatic feeding and sleep cycle.
static bool loRaFishFeeding = false;
static bool loRaFishFeedChasing = false;
static unsigned long loRaFishFeedStarted = 0;
static int loRaFishFeedStartX = 22;
static int loRaFishFeedStartY = 35;
static int loRaFishFeedLastX = 0;
static bool loRaFishFeedLastXValid = false;
static constexpr unsigned long LORAFISH_FEED_DROP_MS = 1300UL;
static constexpr unsigned long LORAFISH_FEED_NOTICE_MS = 250UL;
static constexpr unsigned long LORAFISH_FEED_RUSH_MS = 350UL;
static constexpr unsigned long LORAFISH_FEED_EAT_MS = 150UL;
static constexpr unsigned long LORAFISH_FEED_RETURN_MS = 300UL;
static constexpr unsigned long LORAFISH_FEED_DONE_MS =
  LORAFISH_FEED_DROP_MS + LORAFISH_FEED_EAT_MS + LORAFISH_FEED_RETURN_MS;
static constexpr uint32_t LORAFISH_PACKETS_PER_FEED = 10;

#if defined(LORAFISH_FISH_WANDER) && defined(LORAFISH_TALL_TANK)
// LilyGo T-Watch S3 (tall tank): the fish wanders instead of patrolling
// wall to wall. Time is split into segments; in each one the fish glides to a
// new spot (x anywhere inside the tank margins, y within the middle band that
// TWatchS3TankView moves to the centre of the tall tank), then hovers for the
// rest of the segment. About one segment in six is a quick dart. Every spot is
// derived from the segment number, so the path is still a pure function of
// millis(): feeding, visitors and travel animations keep working unchanged.
struct LoRaFishWanderInfo {
  bool hovering;
  unsigned long hoverElapsed;
};

static uint32_t loRaFishWanderHash(uint32_t n, uint32_t salt) {
  uint32_t h = n * 2654435761UL ^ salt * 0x9E3779B9UL;
  h ^= h >> 15; h *= 0x85EBCA6BUL;
  h ^= h >> 13; h *= 0xC2B2AE35UL;
  h ^= h >> 16;
  return h;
}

static void loRaFishWanderPoint(uint32_t n, uint8_t stage, int w, int& x, int& y) {
  const uint32_t h = loRaFishWanderHash(n, 0x51EDUL + stage);
  const int margin = 20;                 // same sprite-safe margin as the patrol path
  const int span = max(1, w - margin * 2);
  x = margin + (int)(h % (uint32_t)(span + 1));
  y = 30 + (int)((h >> 16) % 19U);       // rows 30-48: keeps every stage's sprite in rows 16-63
}

static void loRaFishWanderPosition(int w, uint8_t stage, unsigned long phaseOffset,
                                   int& x, int& y, bool& right, LoRaFishWanderInfo* info) {
  const unsigned long segMs = stage == 0 ? 5000UL : stage == 1 ? 6000UL : stage >= 3 ? 9500UL : 7500UL;
  const unsigned long t = millis() + phaseOffset;
  const uint32_t n = (uint32_t)(t / segMs);
  const unsigned long into = t % segMs;

  int x0, y0, x1, y1;
  loRaFishWanderPoint(n - 1, stage, w, x0, y0);
  loRaFishWanderPoint(n, stage, w, x1, y1);

  const uint32_t h = loRaFishWanderHash(n, 0xD1CEUL + stage);
  const bool dart = (h % 6U) == 0;
  const unsigned long moveMs = dart ? 500UL : segMs * (50UL + (h >> 8) % 26U) / 100UL;
  float e = 1.0f;
  if (into < moveMs) {
    const float p = into / (float)moveMs;
    e = dart ? 1.0f - (1.0f - p) * (1.0f - p) * (1.0f - p)   // burst, then coast
             : p * p * (3.0f - 2.0f * p);                     // ease in and out
  }
  x = x0 + (int)((x1 - x0) * e);
  y = y0 + (int)((y1 - y0) * e) + (int)(1.0f * sinf((millis() + phaseOffset) / 650.0f));
  right = x1 >= x0;
  if (info) {
    info->hovering = into >= moveMs;
    info->hoverElapsed = info->hovering ? into - moveMs : 0;
  }
}

// A couple of small bubbles drift up from the fish's mouth while it hovers.
static void drawLoRaFishWanderBubbles(DisplayDriver& d, int x, int y, bool right, uint8_t stage,
                                      const LoRaFishWanderInfo& info) {
  if (!info.hovering) return;
  static const int mouth[] = {9, 12, 15, 18};
  const int mx = x + (right ? mouth[min((uint8_t)3, stage)] : -mouth[min((uint8_t)3, stage)]);
  d.setColor(UIColor::secondary_txt);
  for (int i = 0; i < 2; i++) {
    const long age = (long)info.hoverElapsed - 250L - i * 450L;
    if (age < 0 || age > 1800L) continue;
    const int rise = (int)(age / 110L);
    d.drawBubble(mx + (i ? 2 : 0) + (int)(1.5f * sinf(age / 260.0f)), y - 3 - rise, i ? 2 : 3);
  }
}
#endif

static void loRaFishNaturalPositionForStage(int w, uint8_t stage, unsigned long phaseOffset,
                                             int& x, int& y, bool& right) {
#if defined(LORAFISH_FISH_WANDER) && defined(LORAFISH_TALL_TANK)
  loRaFishWanderPosition(w, stage, phaseOffset, x, y, right, nullptr);
#else
  // Keep every fish inside the actual aquarium area.  Visitors use the same
  // smooth triangular swim path as the home fish, just phase-shifted so two
  // fish do not sit on top of each other.
  unsigned long swimPeriod=8000UL;
  if(stage==0) swimPeriod=5200UL;
  else if(stage==1) swimPeriod=6500UL;
  else if(stage>=3) swimPeriod=11000UL;

  unsigned long t=(millis()+phaseOffset)%swimPeriod;
  float phase=t/(float)swimPeriod;
  right=phase<0.5f;

  const int margin=20;                 // sprite-safe left/right tank margin
  const int span=max(1,w-(margin*2));
  x=right ? margin+(int)(span*phase*2.0f)
          : margin+(int)(span*(1.0f-phase)*2.0f);
  y=38+(int)(2.0f*sinf((millis()+phaseOffset)/650.0f));
#endif
}

static void loRaFishNaturalPosition(int w, int& x, int& y, bool& right) {
  loRaFishNaturalPositionForStage(w,fish.evolution,0,x,y,right);
}

// Gameplay and presentation are deliberately separate:
// a meal is credited immediately when RF earns it; this animation is optional.
static bool creditLoRaFishMeal(bool animate) {
  const bool eligible = !loRaFishNeedsAppearanceSetup && !loRaFishNeedsPetSetup &&
      fish.ageMinutes >= LORAFISH_EGG_MINUTES &&
      fish.ageMinutes < LORAFISH_LIFESPAN_MINUTES && !loRaFishIsSleeping();
  if (!loRaFishHappiness.meal(eligible, fish.happiness)) return false;
  scheduleLoRaFishPoop();
  saveLoRaFish();

  if (animate && !loRaFishFeeding) {
    loRaFishFeeding = true;
    loRaFishFeedChasing = false;
    loRaFishFeedStarted = millis();
  }
  return true;
}
static uint32_t loRaFishNextAutoFeed = LORAFISH_PACKETS_PER_FEED;

static bool consumeLoRaFishMeals(bool animate) {
  bool fed = false;
  while (fish.rfEvents >= loRaFishNextAutoFeed) {
    if (creditLoRaFishMeal(animate)) fed = true;
    // Sleeping, egg/memorial and cooldown thresholds are consumed, not queued.
    loRaFishNextAutoFeed += LORAFISH_PACKETS_PER_FEED;
  }
  return fed;
}

// Tamagotchi-style tank hygiene.
static uint8_t loRaFishPoopCount = 0;
static unsigned long loRaFishNextPoopAt = 0;
static bool loRaFishCleaning = false;
static unsigned long loRaFishCleaningStarted = 0;
static constexpr uint8_t LORAFISH_MAX_POOP = 3;
static constexpr unsigned long LORAFISH_CLEAN_MS = 1400UL;

static void scheduleLoRaFishPoop() {
  // 30-90 seconds after a meal. A pending poop is not rescheduled by another meal.
  if (loRaFishNextPoopAt == 0 && loRaFishPoopCount < LORAFISH_MAX_POOP)
    loRaFishNextPoopAt = millis() + 30000UL + (random(60001L));
}

static bool tickLoRaFishPoop() {
  bool cleaned = false;
  if (loRaFishNextPoopAt && (long)(millis() - loRaFishNextPoopAt) >= 0) {
    if (loRaFishPoopCount < LORAFISH_MAX_POOP) loRaFishPoopCount++;
    loRaFishNextPoopAt = 0;
    saveLoRaFishSettings();
  }
  if (loRaFishCleaning && millis() - loRaFishCleaningStarted >= LORAFISH_CLEAN_MS) {
    loRaFishCleaning = false;
    loRaFishPoopCount = 0;
    loRaFishNextPoopAt = 0;
    fish.happiness = min((int)100, (int)fish.happiness + 3);
    saveLoRaFishSettings();
    saveLoRaFish();
    cleaned = true;
  }
  return cleaned;
}

static void startLoRaFishCleaning() {
  if (!loRaFishCleaning && loRaFishPoopCount > 0) {
    loRaFishCleaning = true;
    loRaFishCleaningStarted = millis();
  }
}

static void startLoRaFishFeeding() {
  // Presentation only. Meal state is credited by creditLoRaFishMeal().
  if (!loRaFishFeeding) {
    loRaFishFeeding = true;
    loRaFishFeedChasing = false;
    loRaFishFeedLastXValid = false;
    loRaFishFeedStarted = millis();
  }
}

static void resetLoRaFishPet() {
  // Recreate the initial persisted pet state.
  loRaFishAdoptionEligible = true;
  fish = {LORAFISH_MAGIC, 0, 0, 0, 0, 80, 0};
  loRaFishHappiness.resetCare();
  loRaFishHappyLastMs = millis();
  fishReaction = 0;
  fishReactionUntil = 0;
  loRaFishFeeding = false;
  loRaFishFeedChasing = false;
  loRaFishFeedLastXValid = false;
  loRaFishFeedStarted = 0;
  loRaFishEvolutionFlashUntil = 0;
  loRaFishNextAutoFeed = LORAFISH_PACKETS_PER_FEED;
  loRaFishPoopCount = 0;
  loRaFishNextPoopAt = 0;
  loRaFishCleaning = false;
  loRaFishGeneration = 1;
  loRaFishSpecies=loRaFishEggSpecies=LoRaFishSpecies::freshSpecies;
  loRaFishMysterySelected=false; loRaFishMemorialCaptured=false;
  loRaFishMysterySeed=0; loRaFishNeedsPetSetup=(LORAGOTCHI_SPECIES_EDITION!=0); loRaFishPetSetupField=0;
  loRaFishPendingEgg = false;
  loRaFishMemorialEggSide = 0;
  loRaFishNeedsAppearanceSetup=loRaFishColorDisplay;
  if (!loRaFishColorDisplay) {
    loRaFishColor=LORAFISH_MONOCHROME_COLOR;
    loRaFishScaleColor=LORAFISH_MONOCHROME_COLOR;
    loRaFishEyeColor=LORAFISH_MONOCHROME_COLOR;
  }
#ifdef LORAFISH_UI
  loRaFishSyncDXAppearance();
#endif
  if (loRaFishNeedsAppearanceSetup) {
    loRaFishColorField=0;
    loRaFishPage=9;
  }
  saveLoRaFishSettings();
  fishLastMinute = millis();
  fishLastSave = millis();
  saveLoRaFish();
}

static uint8_t inheritLoRaFishColor(uint8_t localColor,uint8_t visitorColor) {
  return LoRaFishColour::inherit(localColor, visitorColor, (unsigned)random(0,241));
}

// Breeding is same-species only. The guest species arrives from the wire, so it
// must be known to this edition AND equal the local species; a guest with an
// unknown or other-habitat ID can never match and is refused.
static bool loRaFishGuestSameSpecies() {
  return LoRaFishSpecies::editionKnown(loragotchiDXGuest.species) &&
      loragotchiDXGuest.species==loRaFishSpecies;
}

static bool breedLoRaFishWithGuest() {
  if (!loRaFishCanBreed() || !loRaFishGuestSameSpecies()) return false;
  const LoRaFishAppearance local=loRaFishLocalAppearance();
  const LoRaFishAppearance visitor=loRaFishGuestAppearance();
  loRaFishEggAppearance.scales=inheritLoRaFishColor(local.scales,visitor.scales);
  loRaFishEggAppearance.body=inheritLoRaFishColor(local.body,visitor.body);
  loRaFishEggAppearance.eyes=inheritLoRaFishColor(local.eyes,visitor.eyes);
  // Both parents are the same species (gated above), so the egg is that species.
  loRaFishEggSpecies=loRaFishSpecies;
  loRaFishPendingEgg=true;
  loRaFishMemorialEggSide=0;
  saveLoRaFishSettings();
  return true;
}

// LoRaFish uses MeshCore's RTC as its source of truth. If MeshCore has not
// acquired a plausible epoch yet, retain the old build-time + uptime fallback.
static uint32_t buildSecondsOfDay() {
  int hh=0, mm=0, ss=0;
  sscanf(__TIME__, "%d:%d:%d", &hh, &mm, &ss);
  return (uint32_t)hh*3600UL + (uint32_t)mm*60UL + (uint32_t)ss;
}

static bool loRaFishMeshTimeValid(uint32_t epoch) {
  // 2024-01-01 UTC. Avoid treating an unset/near-zero RTC as real time.
  return epoch >= 1704067200UL;
}

static int64_t loRaFishLocalEpoch() {
  const uint32_t epoch = loRaFishRTC ? loRaFishRTC->getCurrentTime() : 0;
  const int64_t baseEpoch = loRaFishMeshTimeValid(epoch) ? epoch
      : (int64_t)DateTime(__DATE__,__TIME__).unixtime() + millis()/1000UL;
  const int64_t localEpoch = baseEpoch + (int32_t)loRaFishMeckOffsetQuarters()*900L;   // Meck: Home offset
  return localEpoch < 0 ? 0 : localEpoch;
}

static bool loRaFishClock(char* timeBuf, size_t timeLen,
                          char* dateBuf, size_t dateLen) {
  const bool meshTimeValid = loRaFishMeshTimeValid(loRaFishRTC ? loRaFishRTC->getCurrentTime() : 0);
  const int64_t localEpoch = loRaFishLocalEpoch();
  DateTime dt((uint32_t)localEpoch);
  static const char* mon[]={"Jan","Feb","Mar","Apr","May","Jun",
                            "Jul","Aug","Sep","Oct","Nov","Dec"};
  snprintf(timeBuf,timeLen,"%02u:%02u",dt.hour(),dt.minute());
  snprintf(dateBuf,dateLen,"%02u %s %04u",dt.day(),mon[dt.month()-1],dt.year());
  return meshTimeValid;
}

static void loRaFishFormatUtcOffset(char* text,size_t textLen,bool includeUtc=true) {
  const int minutes=(int)loRaFishMeckOffsetQuarters()*15;   // Meck: Home offset
  const char sign=minutes<0 ? '-' : '+';
  const int absoluteMinutes=abs(minutes);
  if (includeUtc)
    snprintf(text,textLen,"UTC%c%02d:%02d",sign,absoluteMinutes/60,absoluteMinutes%60);
  else
    snprintf(text,textLen,"%c%02d:%02d",sign,absoluteMinutes/60,absoluteMinutes%60);
}

static uint8_t fishEvolutionForAge(uint32_t mins) {
  // evolution still describes the fish after hatching; egg is age-driven.
  if (mins < 60) return 0;             // Fry
  if (mins < 6UL*60UL) return 1;       // Young
  if (mins < 3UL*24UL*60UL) return 2;  // Adult
  return 3;                            // Elder
}

static const char* fishStageName() {
  return LoRaFishSpecies::lifeStage(loRaFishSpecies, fish.evolution);
}

// Preserve the 24-byte settings prefix and 12-byte HAP1 tail. AQU1 is an
// optional eight-byte extension. HUE1 appends ten bytes of finer colour genes;
// legacy readers keep the nearest-palette values in the original prefix.
static constexpr uint32_t LORAFISH_AQUARIUM_SETTINGS_MAGIC = 0x31555141UL; // "AQU1"
static constexpr size_t LORAFISH_SETTINGS_SIZE = 106;   // v1.2.0 layout up to ART1 (Meck-P4: no DIM1)
static constexpr uint32_t LORAFISH_CHECKPOINT_MS = 5UL * 60000UL;
static constexpr uint32_t LORAFISH_SAVE_RETRY_MS = 5000UL;
static uint8_t lastWrittenLoRaFishSettings[LORAFISH_SETTINGS_SIZE];
static bool haveLastWrittenLoRaFishSettings = false;
static bool loRaFishSettingsSaveFailed = false;
static bool loRaFishSaveFailed = false;
static uint32_t loRaFishSettingsLastAttempt = 0;
static uint32_t loRaFishLastAttempt = 0;

static void encodeLoRaFishSettings(uint8_t* data) {
  const uint8_t prefix[] = {
      loRaFishTimeoutAwakeSetting, loRaFishPoopCount, loRaFishTheme, LoRaFishColour::fallback(loRaFishColor),
      loRaFishSleepHour, loRaFishWakeHour, (uint8_t)loRaFishUtcOffsetQuarters,
      loRaFishTimeoutAsleepSetting, loRaFishBrightnessSetting, loRaFishAlwaysOnDimSetting,
      loRaFishBuzzerVolume, loRaFishWakeSound, loRaFishSleepSound, loRaFishMessageSound,
      LoRaFishColour::fallback(loRaFishScaleColor), LoRaFishColour::fallback(loRaFishEyeColor)};
  memcpy(data, prefix, sizeof(prefix));
  memcpy(data + 16, &loRaFishGeneration, 2);
  data[18] = loRaFishPendingEgg ? 1 : 0;
  data[19] = LoRaFishColour::fallback(loRaFishEggAppearance.scales);
  data[20] = LoRaFishColour::fallback(loRaFishEggAppearance.body);
  data[21] = LoRaFishColour::fallback(loRaFishEggAppearance.eyes);
  data[22] = loRaFishNeedsAppearanceSetup ? 1 : 0;
  data[23] = loRaFishSimulationMode ? 1 : 0;
  memcpy(data + 24, &LORAFISH_HAPPY_SETTINGS_MAGIC, 4);
  memcpy(data + 28, &loRaFishHappiness.awakeMs, 4);
  memcpy(data + 32, &loRaFishHappiness.mealCooldownMs, 4);
  memcpy(data + 36, &LORAFISH_AQUARIUM_SETTINGS_MAGIC, 4);
  memcpy(data + 40, &loRaFishHappiness.aquariumCooldownMs, 4);
  memcpy(data + 44, "HUE1", 4);
  data[48]=loRaFishColor; data[49]=loRaFishScaleColor; data[50]=loRaFishEyeColor;
  data[51]=loRaFishEggAppearance.body; data[52]=loRaFishEggAppearance.scales;
  data[53]=loRaFishEggAppearance.eyes;
  memcpy(data + 54, "MON1", 4);
  data[58]=loRaFishMonoDisplayColour;
  data[59]=0;
  LoRaFishSpecies::encode(data+60,loRaFishSpecies,loRaFishEggSpecies,loRaFishMysterySeed,loRaFishNeedsPetSetup);
  // LoRagotchi-DX v1.2.0 tail. Meck-P4 has no orientation or partial-update
  // settings, so ORI1 and UPD1 carry their defaults (0) to keep the layout.
  memcpy(data + 78, "ORI1", 4);
  data[82] = 0;
  data[83] = 0;
  memcpy(data + 84, "UPD1", 4); data[88] = 0; data[89] = 0;
  memcpy(data+90,"ART1",4);
  data[94]=loRaFishMysterySelected; data[95]=loRaFishMemorialCaptured;
  for(unsigned i=0;i<4;++i) data[96+i]=(uint8_t)(loRaFishMemorialKey>>(8*i));
  data[100]=loRaFishMemorialBody; data[101]=loRaFishMemorialScales;
  data[102]=1; data[103]=0;
  const uint16_t artCRC=LoRaFishSpecies::checksum(data+90,14);
  data[104]=artCRC; data[105]=artCRC>>8;
}

static const char* loRaFishRecordKey(const char* path) {
  if (!strcmp(path,"/lorafish.cfg")) return "cfg";
  if (!strcmp(path,"/lfegg0.dat")) return "egg0";
  if (!strcmp(path,"/lfegg1.dat")) return "egg1";
  if (!strcmp(path,LoRaFishSafeSave::kBak)) return "statebak";
  if (!strcmp(path,LoRaFishIdentity::kMain)) return "id";
  if (!strcmp(path,LoRaFishIdentity::kBak)) return "idbak";
  if (!strcmp(path,LoRaFishIdentity::kTmp)) return "idtmp";
  return "state";
}

static bool writeLoRaFishRecord(const char* path, const uint8_t* data, size_t size) {
#if defined(LORAFISH_TDECK_NVS) && defined(ESP32)
  LoRaFishNVSFile f(loRaFishRecordKey(path), true);
#elif defined(ESP32)
  File f = SPIFFS.open(path, FILE_WRITE);
#elif defined(NRF52_PLATFORM) || defined(STM32_PLATFORM)
  // Adafruit FILE_O_WRITE appends: retain replacement, not append-to-old-record.
  if (InternalFS.exists(path) && !InternalFS.remove(path)) return false;
  File f = InternalFS.open(path, FILE_O_WRITE);
#else
  return false;
#endif
#if defined(ESP32) || defined(NRF52_PLATFORM) || defined(STM32_PLATFORM)
  if (!f) return false;
  bool complete = f.write(data, size) == size;
#if defined(LORAFISH_TDECK_NVS) && defined(ESP32)
  complete = f.close() && complete;
#else
  f.close(); // These APIs return void: byte-count success is not power-loss atomicity.
#endif
  return complete;
#endif
}

// Pet-save storage for LoRaFishSafeSave (LoRagotchi-DX v1.2.0). Whole-file
// replace goes through writeLoRaFishRecord. On the P4 these are files on the SD
// card (the SPIFFS stand-in above).
struct LoRaFishPetStore {
  bool hasRename() const { return true; }
  bool write(const char* path, const uint8_t* data, size_t len) {
    return writeLoRaFishRecord(path, data, len);
  }
  int read(const char* path, uint8_t* buf, size_t cap) {
    File f = SPIFFS.open(path, FILE_READ);
    if (!f) return -1;
    const size_t n = f.size();
    int got = -2;
    if (n <= cap) got = (n == 0 || (size_t)f.read(buf, n) == n) ? (int)n : -2;
    f.close();
    return got;
  }
  bool exists(const char* path) {
    uint8_t one[LoRaFishSafeSave::kMaxBlob];
    return read(path, one, sizeof(one)) != -1;
  }
  bool remove(const char* path) { return SPIFFS.remove(path); }
  bool rename(const char* from, const char* to) {
    // FAT refuses to rename onto an existing name, so the old one goes first.
    // Not atomic: if power fails in between, the complete tmp copy is used on boot.
    if (SPIFFS.exists(to) && !SPIFFS.remove(to)) return false;
    return SPIFFS.rename(from, to);
  }
};
static LoRaFishPetStore loRaFishPetStore;

// ---- static pet identity (/lorafish.id): name, species, colour genes -------------------------------
// LoRagotchi-DX v1.2.0. The file is separate from the pet record (/lorafish.dat, unchanged) and from
// /lorafish.cfg. It does not exist until a name is set or the species/colours change from what the pet
// had at start-up; with no file the pet behaves exactly as before. See LoRaFishIdentity.h.
static LoRaFishIdentity::Identity loRaFishIdentityLast;   // what /lorafish.id holds (or, with no file, the start-up state)
static bool loRaFishIdentityFailed = false;
static uint32_t loRaFishIdentityLastAttempt = 0;
static bool loRaFishPetRestored = false;                  // set by loadLoRaFish(): a pet record was found

static LoRaFishIdentity::Identity loRaFishIdentityNow() {
  LoRaFishIdentity::Identity id;
  memset(&id, 0, sizeof(id));
  strncpy(id.name, loRaFishIdName, LoRaFishIdentity::kNameMax);
  id.species = LoRaFishSpecies::known(loRaFishSpecies) ? loRaFishSpecies : (uint16_t)LoRaFishSpecies::TropicalFish;
  id.body = LoRaFishColour::valid(loRaFishColor) ? loRaFishColor : LoRaFishColour::fallback(loRaFishColor);
  id.accent = LoRaFishColour::valid(loRaFishScaleColor) ? loRaFishScaleColor : LoRaFishColour::fallback(loRaFishScaleColor);
  id.eyes = LoRaFishColour::valid(loRaFishEyeColor) ? loRaFishEyeColor : LoRaFishColour::fallback(loRaFishEyeColor);
  return id;
}

// At start-up, after the pet record and settings are loaded. A missing or damaged file changes nothing.
static void loadLoRaFishIdentity() {
  loRaFishIdName[0] = 0;
  loRaFishIdentityLast = loRaFishIdentityNow();
  loRaFishIdentityFailed = false;
  if (!loRaFishPetRestored) return;            // a brand-new pet: an old file belongs to a pet that is gone
  LoRaFishIdentity::Identity id = loRaFishIdentityLast;
  if (LoRaFishIdentity::load(loRaFishPetStore, id) == LoRaFishSafeSave::None) return;
  strncpy(loRaFishIdName, id.name, LoRaFishIdentity::kNameMax);
  loRaFishIdName[LoRaFishIdentity::kNameMax] = 0;
  // An unknown species in the settings (saved by newer firmware) is kept as it is, never replaced by a stale file.
  if (!loRaFishNeedsPetSetup && LoRaFishSpecies::known(loRaFishSpecies) && LoRaFishSpecies::editionKnown(id.species))
    loRaFishSpecies = id.species;
  loRaFishColor = id.body; loRaFishScaleColor = id.accent; loRaFishEyeColor = id.eyes;
  loRaFishIdentityLast = loRaFishIdentityNow();
}

// Called whenever the settings are saved: species and colours live in /lorafish.cfg as before, and a
// change is copied to /lorafish.id (created here the first time). Writes only when something differs.
static void syncLoRaFishIdentity() {
  // A species this firmware does not know (or an invalid gene) cannot be written as it is, and must not be
  // replaced by a stand-in either: leave the file alone until the pet has a species it can describe.
  if (!LoRaFishSpecies::known(loRaFishSpecies) || !LoRaFishColour::valid(loRaFishColor) ||
      !LoRaFishColour::valid(loRaFishScaleColor) || !LoRaFishColour::valid(loRaFishEyeColor)) return;
  const LoRaFishIdentity::Identity now = loRaFishIdentityNow();
  if (LoRaFishIdentity::same(now, loRaFishIdentityLast)) return;
  const uint32_t t = millis();
  if (loRaFishIdentityFailed && t - loRaFishIdentityLastAttempt < LORAFISH_SAVE_RETRY_MS) return;
  loRaFishIdentityLastAttempt = t;
  if (!LoRaFishIdentity::commit(loRaFishPetStore, now)) { loRaFishIdentityFailed = true; return; }
  loRaFishIdentityFailed = false;
  loRaFishIdentityLast = now;
}

static bool loRaFishPetRecordValid(const uint8_t* rec, size_t len) {
  uint32_t magic = 0;
  if (len < sizeof(magic)) return false;
  memcpy(&magic, rec, sizeof(magic));
  return (len == sizeof(LoRaFishStateV1) && magic == LORAFISH_MAGIC_V1) ||
         (len == sizeof(LoRaFishState) && magic == LORAFISH_MAGIC);
}

static void saveLoRaFishSettings() {
  const uint32_t now = millis();
  if (loRaFishSettingsSaveFailed &&
      now - loRaFishSettingsLastAttempt < LORAFISH_SAVE_RETRY_MS) return;
  uint8_t data[LORAFISH_SETTINGS_SIZE];
  encodeLoRaFishSettings(data);
  if (!loRaFishSettingsSaveFailed && haveLastWrittenLoRaFishSettings &&
      memcmp(data, lastWrittenLoRaFishSettings, sizeof(data)) == 0) {
    loRaFishHappyLastSavedMs = now;
    syncLoRaFishIdentity();
    return;
  }
  loRaFishSettingsLastAttempt = now;
  if (!writeLoRaFishRecord("/lorafish.cfg", data, sizeof(data))) {
    loRaFishSettingsSaveFailed = true;
    return;
  }
  memcpy(lastWrittenLoRaFishSettings, data, sizeof(data));
  haveLastWrittenLoRaFishSettings = true;
  loRaFishSettingsSaveFailed = false;
  lastWrittenLoRaFishHappiness = loRaFishHappiness;
  haveLastWrittenLoRaFishHappiness = true;
  loRaFishHappyLastSavedMs = now;
  syncLoRaFishIdentity();
}

static void loadLoRaFishSettings() {
  // Only a genuinely fresh game starts with the edition default. Established
  // legacy DAT saves still default to fish when SPC1 is absent/corrupt.
  loRaFishSpecies=loRaFishEggSpecies=loRaFishNeedsPetSetup ?
      LoRaFishSpecies::freshSpecies : LoRaFishSpecies::TropicalFish;
  loRaFishMysterySeed=0;
  loRaFishMysterySelected=false; loRaFishMemorialCaptured=false;
  loRaFishMemorialKey=0; loRaFishMemorialBody=loRaFishMemorialScales=0;
  haveLastWrittenLoRaFishSettings = false;
  loRaFishSettingsSaveFailed = false;
  loRaFishHappiness = {};
  haveLastWrittenLoRaFishHappiness = false;
  loRaFishHappyLastMs = loRaFishHappyLastSavedMs = millis();
#if defined(LORAFISH_TDECK_NVS) && defined(ESP32)
  LoRaFishNVSFile f("cfg", false);
#elif defined(ESP32)
  File f = SPIFFS.open("/lorafish.cfg", FILE_READ);
#elif defined(NRF52_PLATFORM) || defined(STM32_PLATFORM)
  File f = InternalFS.open("/lorafish.cfg", FILE_O_READ);
#else
  File f;
#endif
#if defined(ESP32) || defined(NRF52_PLATFORM) || defined(STM32_PLATFORM)
  if (f) {
    uint8_t timeout=0;
    const bool hasTimeout=f.read(&timeout,1)==1;
    uint8_t poop=0;
    if (f.read(&poop,1)==1 && poop<=LORAFISH_MAX_POOP) loRaFishPoopCount=poop;
    uint8_t theme=0;
    if (f.read(&theme,1)==1 && theme<loRaFishThemeCount()) loRaFishTheme=theme;
    uint8_t color=0;
    if (f.read(&color,1)==1 && color<=LORAFISH_MONOCHROME_COLOR) loRaFishColor=color;
    loRaFishScaleColor=loRaFishColor;
    loRaFishEyeColor=loRaFishColor;
    uint8_t sleepHour=0;
    if (f.read(&sleepHour,1)==1 && sleepHour<24) loRaFishSleepHour=sleepHour;
    uint8_t wakeHour=0;
    if (f.read(&wakeHour,1)==1 && wakeHour<24) loRaFishWakeHour=wakeHour;
    int8_t utcOffset=0;
    if (f.read((uint8_t*)&utcOffset,1)==1 && utcOffset>=-48 && utcOffset<=56)
      loRaFishUtcOffsetQuarters=utcOffset;
    uint8_t asleepTimeout=0;
    if (f.read(&asleepTimeout,1)==1) {
      if (timeout<=5) loRaFishTimeoutAwakeSetting=timeout;
      if (asleepTimeout<=5) loRaFishTimeoutAsleepSetting=asleepTimeout;
    } else if (hasTimeout && timeout<=3) {
      loRaFishTimeoutAwakeSetting=timeout==3 ? 5 : timeout;
      loRaFishTimeoutAsleepSetting=loRaFishTimeoutAwakeSetting;
    }
    uint8_t brightness=0;
    if (f.read(&brightness,1)==1 && brightness<4) loRaFishBrightnessSetting=brightness;
    uint8_t dimSetting=0;
    if (f.read(&dimSetting,1)==1 && dimSetting<3) loRaFishAlwaysOnDimSetting=dimSetting;
    uint8_t volume=0;
    if (f.read(&volume,1)==1 && volume<5) loRaFishBuzzerVolume=volume;
    uint8_t wakeSound=0;
    if (f.read(&wakeSound,1)==1 && wakeSound<4) loRaFishWakeSound=wakeSound;
    uint8_t sleepSound=0;
    if (f.read(&sleepSound,1)==1 && sleepSound<3) loRaFishSleepSound=sleepSound;
    uint8_t messageSound=0;
    if (f.read(&messageSound,1)==1 && messageSound<4) loRaFishMessageSound=messageSound;
    uint8_t traitColor=loRaFishColor;
    const bool hasScaleTrait=f.read(&traitColor,1)==1 && traitColor<=LORAFISH_MONOCHROME_COLOR;
    if (hasScaleTrait) loRaFishScaleColor=traitColor;
    traitColor=loRaFishColor;
    const bool hasEyeTrait=f.read(&traitColor,1)==1 && traitColor<=LORAFISH_MONOCHROME_COLOR;
    if (hasEyeTrait) loRaFishEyeColor=traitColor;
    loRaFishAppearanceLoaded=hasScaleTrait && hasEyeTrait;
    if (!hasScaleTrait || !hasEyeTrait) {
      if (!loRaFishColorDisplay) {
        loRaFishColor=LORAFISH_MONOCHROME_COLOR;
        loRaFishScaleColor=LORAFISH_MONOCHROME_COLOR;
        loRaFishEyeColor=LORAFISH_MONOCHROME_COLOR;
      } else {
        loRaFishScaleColor=loRaFishColor;
        loRaFishEyeColor=loRaFishColor;
      }
    }
    uint16_t generation=1;
    if (f.read((uint8_t*)&generation,sizeof(generation))==sizeof(generation) && generation>0)
      loRaFishGeneration=generation;
    uint8_t hasEgg=0;
    if (f.read(&hasEgg,1)==1) loRaFishPendingEgg=hasEgg!=0;
    traitColor=loRaFishColor;
    if (f.read(&traitColor,1)==1 && traitColor<=LORAFISH_MONOCHROME_COLOR)
      loRaFishEggAppearance.scales=traitColor;
    traitColor=loRaFishColor;
    if (f.read(&traitColor,1)==1 && traitColor<=LORAFISH_MONOCHROME_COLOR)
      loRaFishEggAppearance.body=traitColor;
    traitColor=loRaFishColor;
    if (f.read(&traitColor,1)==1 && traitColor<=LORAFISH_MONOCHROME_COLOR)
      loRaFishEggAppearance.eyes=traitColor;
    uint8_t appearanceSetup=0;
    if (f.read(&appearanceSetup,1)==1) loRaFishNeedsAppearanceSetup=appearanceSetup!=0;
    uint8_t simulationMode=0;
    if (f.read(&simulationMode,1)==1) loRaFishSimulationMode=simulationMode!=0;
    uint32_t happyMagic = 0;
    LoRaFishHappiness happy;
    const bool hasHappyMagic = f.read((uint8_t*)&happyMagic, sizeof(happyMagic)) == sizeof(happyMagic);
    const bool hasAwakeMs = f.read((uint8_t*)&happy.awakeMs, sizeof(happy.awakeMs)) == sizeof(happy.awakeMs);
    const bool hasMealMs = f.read((uint8_t*)&happy.mealCooldownMs, sizeof(happy.mealCooldownMs)) == sizeof(happy.mealCooldownMs);
    if (hasHappyMagic && hasAwakeMs && hasMealMs &&
        happyMagic == LORAFISH_HAPPY_SETTINGS_MAGIC &&
        happy.valid()) {
      loRaFishHappiness = happy;
      lastWrittenLoRaFishHappiness = happy;
      haveLastWrittenLoRaFishHappiness = true;
    }
    uint32_t aquariumMagic = 0, aquariumCooldown = 0;
    if (f.size() > 36) loRaFishHappiness.aquariumCooldownMs = LoRaFishHappiness::aquariumMs;
    if (f.read((uint8_t*)&aquariumMagic, sizeof(aquariumMagic)) == sizeof(aquariumMagic) &&
        aquariumMagic == LORAFISH_AQUARIUM_SETTINGS_MAGIC) {
      // A recognized but damaged new tail must not shorten the reward cap.
      loRaFishHappiness.aquariumCooldownMs = LoRaFishHappiness::aquariumMs;
      if (f.read((uint8_t*)&aquariumCooldown, sizeof(aquariumCooldown)) == sizeof(aquariumCooldown) &&
          aquariumCooldown <= LoRaFishHappiness::aquariumMs)
        loRaFishHappiness.aquariumCooldownMs = aquariumCooldown;
    }
    uint8_t hues[10] = {};
    if (f.read(hues, sizeof(hues)) == sizeof(hues) && !memcmp(hues, "HUE1", 4)) {
      bool valid = true;
      for (unsigned i=4; i<10; ++i) valid = valid && LoRaFishColour::valid(hues[i]);
      if (valid) {
        loRaFishColor=hues[4]; loRaFishScaleColor=hues[5]; loRaFishEyeColor=hues[6];
        loRaFishEggAppearance={hues[8],hues[7],hues[9]};
      }
    }
    uint8_t mono[6] = {};
    if (f.read(mono, sizeof(mono)) == sizeof(mono) && !memcmp(mono, "MON1", 4) &&
        mono[4] < LORAFISH_MONO_DISPLAY_COLOUR_COUNT) {
      loRaFishMonoDisplayColour = mono[4];
      loRaFishMonoDisplayColourKnown = true;
    }
    uint8_t speciesTail[LoRaFishSpecies::savedSize]={};
    if (f.read(speciesTail,sizeof(speciesTail))==sizeof(speciesTail))
      LoRaFishSpecies::decode(speciesTail,sizeof(speciesTail),loRaFishSpecies,
          loRaFishEggSpecies,loRaFishMysterySeed,loRaFishNeedsPetSetup);
    uint8_t orientation[6] = {};   // ORI1: not used on Meck-P4, read past it
    (void)f.read(orientation, sizeof(orientation));
    uint8_t update[6] = {};        // UPD1: not used on Meck-P4, read past it
    (void)f.read(update, sizeof(update));
    uint8_t art[16]={};
    if(f.read(art,sizeof(art))==sizeof(art) && !memcmp(art,"ART1",4) &&
        art[4]<=1 && art[5]<=1 && LoRaFishColour::valid(art[10]) &&
        LoRaFishColour::valid(art[11]) && art[12]==1 && art[13]==0 &&
        LoRaFishSpecies::checksum(art,14)==(uint16_t)(art[14]|art[15]<<8)) {
      loRaFishMysterySelected=art[4]; loRaFishMemorialCaptured=art[5];
      for(unsigned i=0;i<4;++i) loRaFishMemorialKey|=(uint32_t)art[6+i]<<(8*i);
      loRaFishMemorialBody=art[10]; loRaFishMemorialScales=art[11];
    }
    if (!LORAGOTCHI_SPECIES_EDITION) loRaFishNeedsPetSetup=false;
    if (loRaFishNeedsPetSetup && !loRaFishAdoptionEligible) loRaFishPage=LORAFISH_PET_SETUP_PAGE;
    lastWrittenLoRaFishHappiness = loRaFishHappiness;
    uint8_t canonical[LORAFISH_SETTINGS_SIZE];
    encodeLoRaFishSettings(canonical);
#if !defined(LORAFISH_TDECK_NVS)
    if (f.size() == sizeof(canonical) && f.seek(0) &&
        f.read(lastWrittenLoRaFishSettings, sizeof(canonical)) == sizeof(canonical)) {
      haveLastWrittenLoRaFishSettings =
          memcmp(canonical, lastWrittenLoRaFishSettings, sizeof(canonical)) == 0;
    }
#endif
    f.close();
  }
#endif
}

static bool sameLoRaFishRecord(const LoRaFishState& a, const LoRaFishState& b) {
  return a.magic == b.magic && a.ageMinutes == b.ageMinutes &&
         a.rfEvents == b.rfEvents && a.messages == b.messages &&
         a.txAcks == b.txAcks && a.happiness == b.happiness &&
         a.evolution == b.evolution && a.dxVisits == b.dxVisits &&
         a.longestUptimeMinutes == b.longestUptimeMinutes;
}

static LoRaFishState lastWrittenLoRaFish;
static bool haveLastWrittenLoRaFish = false;

static void saveLoRaFish() {
  // Care/transitions call this immediately; routine counters use a fixed maximum
  // checkpoint age. Only elapsed Happy timing waits for the five-minute checkpoint.
  const bool timingChanged = !loRaFishHappiness.same(lastWrittenLoRaFishHappiness);
  if (!haveLastWrittenLoRaFishHappiness || (timingChanged &&
      (loRaFishHappiness.mealCooldownMs > lastWrittenLoRaFishHappiness.mealCooldownMs ||
       loRaFishHappiness.aquariumCooldownMs > lastWrittenLoRaFishHappiness.aquariumCooldownMs ||
       loRaFishHappiness.awakeMs < lastWrittenLoRaFishHappiness.awakeMs ||
       (uint32_t)(millis() - loRaFishHappyLastSavedMs) >= 5UL*60000UL)))
    saveLoRaFishSettings();
  const uint32_t now = millis();
  if (loRaFishSaveFailed && now - loRaFishLastAttempt < LORAFISH_SAVE_RETRY_MS) return;
  if (!loRaFishSaveFailed && haveLastWrittenLoRaFish &&
      sameLoRaFishRecord(lastWrittenLoRaFish, fish)) {
    fishLastSave = now;
    return;
  }
  loRaFishLastAttempt = now;
  if (!LoRaFishSafeSave::commit(loRaFishPetStore, (const uint8_t*)&fish, sizeof(fish))) {
    loRaFishSaveFailed = true;
    return;
  }
  loRaFishSaveFailed = false;
  lastWrittenLoRaFish = fish;
  haveLastWrittenLoRaFish = true;
  fishLastSave = now;
}

static void loadLoRaFish() {
  haveLastWrittenLoRaFish = false;
  loRaFishSaveFailed = false;
  bool restored=false;
  uint8_t rec[LoRaFishSafeSave::kMaxRecord];
  size_t recLen = 0;
  const LoRaFishSafeSave::Source source =
      LoRaFishSafeSave::load(loRaFishPetStore, loRaFishPetRecordValid, rec, &recLen);
  if (source != LoRaFishSafeSave::None && recLen == sizeof(LoRaFishStateV1)) {
    LoRaFishStateV1 old;
    memcpy(&old, rec, sizeof(old));
    fish = {LORAFISH_MAGIC, old.ageMinutes, old.rfEvents, old.messages,
            old.txAcks, old.happiness, old.evolution, 0, 0};
    restored=true;
    printf("[LFG2] migrated LFM1 fish record\n");
  } else if (source != LoRaFishSafeSave::None && recLen == sizeof(fish)) {
    LoRaFishState tmp;
    memcpy(&tmp, rec, sizeof(tmp));
    fish = tmp;
    restored=true;
    // Only a verified main copy counts as "already on the card". A recovered,
    // unsealed or older-firmware copy is rewritten at the next save.
    if (source == LoRaFishSafeSave::Main) {
      lastWrittenLoRaFish = tmp;
      haveLastWrittenLoRaFish = true;
    } else {
      printf("[LFG2] pet save recovered from %s\n",
             source == LoRaFishSafeSave::Tmp ? "tmp" :
             source == LoRaFishSafeSave::Bak ? "backup" : "older format");
    }
  }
  loRaFishPetRestored=restored;
  loRaFishNeedsPetSetup=(LORAGOTCHI_SPECIES_EDITION!=0) && !restored; loRaFishPetSetupField=0;
  loRaFishAdoptionEligible=!restored;
  loRaFishNeedsAppearanceSetup=!restored && loRaFishColorDisplay;
  if (loRaFishNeedsAppearanceSetup) {
    loRaFishPage=9;
    loRaFishColorField=0;
  }
  fish.evolution = fishEvolutionForAge(fish.ageMinutes);
  printf("[LFG2] loaded restored=%d age=%lu visits=%lu longestUp=%lu\n",
                restored ? 1 : 0,(unsigned long)fish.ageMinutes,
                (unsigned long)fish.dxVisits,(unsigned long)fish.longestUptimeMinutes);
  fishLastMinute = millis();
  fishLastSave = millis();
  loRaFishNextAutoFeed =
      ((fish.rfEvents / LORAFISH_PACKETS_PER_FEED) + 1) * LORAFISH_PACKETS_PER_FEED;
}

#include "LoRaFishAdoption.h"

static void ensureLoRaFishOffspring() {
  if (fish.ageMinutes < LORAFISH_LIFESPAN_MINUTES) return;
  bool captured=false;
  if (!loRaFishMemorialCaptured) {
    loRaFishMemorialKey=LoRaFishLifeArt::identity(loRaFishMysterySeed,loRaFishGeneration,
        loRaFishSpecies,loRaFishColor,loRaFishScaleColor,loRaFishEyeColor);
    loRaFishMemorialBody=loRaFishColor; loRaFishMemorialScales=loRaFishScaleColor;
    loRaFishMemorialCaptured=true; captured=true;
  }
  if (loRaFishPendingEgg) {
    if(captured) saveLoRaFishSettings();
    return;
  }
  // Self-fertilise only when no visitor-bred egg exists. With a single parent,
  // all three inherited traits are its own, including Mono.
  loRaFishEggSpecies=loRaFishSpecies;
  loRaFishEggAppearance=loRaFishLocalAppearance();
  loRaFishPendingEgg=true;
  loRaFishMemorialEggSide=0;
  saveLoRaFishSettings();
}

static void hatchLoRaFishOffspring() {
  if (!loRaFishPendingEgg) return;
  // DX visits and uptime records belong to the device, so they survive a hatch.
  const uint32_t keepVisits = fish.dxVisits;
  const uint32_t keepUptime = fish.longestUptimeMinutes;
  fish = {LORAFISH_MAGIC, 0, 0, 0, 0, 80, 0, keepVisits, keepUptime};
  loRaFishHappiness.resetCare();
  loRaFishHappyLastMs = millis();
  loRaFishSpecies=loRaFishEggSpecies;
  loRaFishMysterySelected=false; loRaFishMemorialCaptured=false;
  loRaFishColor=loRaFishEggAppearance.body;
  loRaFishScaleColor=loRaFishEggAppearance.scales;
  loRaFishEyeColor=loRaFishEggAppearance.eyes;
  if (loRaFishGeneration<65535) loRaFishGeneration++;
  loRaFishPendingEgg=false;
  loRaFishMemorialEggSide=0;
  loRaFishPoopCount=0;
  loRaFishNextPoopAt=0;
  loRaFishCleaning=false;
  loRaFishFeeding=false;
  loRaFishFeedChasing=false;
  loRaFishFeedLastXValid=false;
  loRaFishEvolutionFlashUntil=0;
  loRaFishHatchMelodyPlayed=false;
  loRaFishNextAutoFeed=LORAFISH_PACKETS_PER_FEED;
  fishLastMinute=millis();
  fishLastSave=millis();
#ifdef LORAFISH_UI
  loRaFishSyncDXAppearance();
#endif
  saveLoRaFishSettings();
  saveLoRaFish();
}

static void advanceLoRaFishHappiness(uint32_t until) {
  const uint32_t elapsed = until - loRaFishHappyLastMs;
  if (!elapsed) return;
  const uint32_t now = millis();
  const uint32_t localNowMs = (uint32_t)(loRaFishLocalEpoch() % 86400) * 1000UL + now % 1000UL;
  const uint32_t behind = now - until;
  const uint32_t localEndMs = (localNowMs + LoRaFishHappiness::dayMs -
      behind % LoRaFishHappiness::dayMs) % LoRaFishHappiness::dayMs;
  const bool living = !loRaFishNeedsAppearanceSetup && !loRaFishNeedsPetSetup &&
      fish.ageMinutes >= LORAFISH_EGG_MINUTES && fish.ageMinutes < LORAFISH_LIFESPAN_MINUTES;
  loRaFishHappiness.advance(elapsed, living, localEndMs, loRaFishSleepHour,
                           loRaFishWakeHour, loRaFishPoopCount, fish.happiness);
  loRaFishHappyLastMs = until;
}

static void checkpointLoRaFish(uint32_t now) {
  if (loRaFishSettingsSaveFailed ||
      now - loRaFishHappyLastSavedMs >= LORAFISH_CHECKPOINT_MS) saveLoRaFishSettings();
  if (loRaFishSaveFailed || now - fishLastSave >= LORAFISH_CHECKPOINT_MS) saveLoRaFish();
}

// Only LoRagotchi-controlled shutdown/restart. Shared MeshCore reboot paths stay unchanged.
static void flushLoRaFish() {
  tickLoRaFish();
  // One final attempt even if a previous failure is inside the retry backoff.
  loRaFishSettingsLastAttempt = loRaFishLastAttempt = millis() - LORAFISH_SAVE_RETRY_MS;
  saveLoRaFishSettings();
  saveLoRaFish();
}

static void tickLoRaFish() {
  const uint32_t now = millis();
  const uint8_t previousHappiness = fish.happiness;
  if (loRaFishNeedsAppearanceSetup || loRaFishAdoptionEligible || loRaFishNeedsPetSetup) {
    advanceLoRaFishHappiness(now);
    fishLastMinute=now;
    checkpointLoRaFish(now);
    return;
  }
  const uint32_t uptimeMinutes = now / 60000UL;
  if (uptimeMinutes > fish.longestUptimeMinutes) fish.longestUptimeMinutes = uptimeMinutes;
  // Also recover pets saved on the memorial by firmware without the fallback.
  ensureLoRaFishOffspring();
  while (now - fishLastMinute >= 60000UL) {
    fishLastMinute += 60000UL;
    advanceLoRaFishHappiness(fishLastMinute);
    fish.ageMinutes++;
    uint8_t previousEvolution=fish.evolution;
    fish.evolution = fishEvolutionForAge(fish.ageMinutes);
    if (fish.ageMinutes >= LORAFISH_EGG_MINUTES && fish.evolution != previousEvolution)
      loRaFishEvolutionFlashUntil=millis()+5000UL;
    if (fish.ageMinutes == LORAFISH_EGG_MINUTES) {
      loRaFishHatchMelodyPlayed = false; // UITask::loop will play it once.
    }
    ensureLoRaFishOffspring();
    if (loRaFishPendingEgg &&
        fish.ageMinutes >= LORAFISH_LIFESPAN_MINUTES + LORAFISH_EGG_MINUTES) {
      hatchLoRaFishOffspring();
      break;
    }
    // Persist real lifecycle boundaries immediately; ordinary catch-up saves
    // are coalesced after the loop, not one write per historical five minutes.
    if (fish.ageMinutes == LORAFISH_EGG_MINUTES ||
        fish.ageMinutes == LORAFISH_LIFESPAN_MINUTES ||
        fish.evolution != previousEvolution) saveLoRaFish();
  }
  advanceLoRaFishHappiness(now);
  if (fish.happiness != previousHappiness) saveLoRaFish();
  checkpointLoRaFish(now);
}

static void reactLoRaFish(uint8_t reaction) {
  fishReaction = reaction;
  fishReactionUntil = millis() + 2500UL;
  fish.rfEvents++;
}

// -----------------------------------------------------------------------------
// LoRaFish drawing compatibility helpers
//
// MeshCore's DisplayDriver intentionally exposes a smaller primitive API than
// the U8g2-style driver used by the standalone/roaming LoRaFish firmware.
// Build pixels and arbitrary lines from fillRect(), which DisplayDriver supports.
// -----------------------------------------------------------------------------
static inline void fishPixel(DisplayDriver& display, int x, int y) {
  display.fillRect(x, y, 1, 1);
}

static void fishLine(DisplayDriver& display, int x0, int y0, int x1, int y1) {
  // Integer Bresenham line. No heap allocation and fine for this tiny sprite.
  int dx = abs(x1 - x0);
  int sx = (x0 < x1) ? 1 : -1;
  int dy = -abs(y1 - y0);
  int sy = (y0 < y1) ? 1 : -1;
  int err = dx + dy;

  while (true) {
    fishPixel(display, x0, y0);
    if (x0 == x1 && y0 == y1) break;

    int e2 = 2 * err;
    if (e2 >= dy) {
      err += dy;
      x0 += sx;
    }
    if (e2 <= dx) {
      err += dx;
      y0 += sy;
    }
  }
}

// helper

static void maskAdultFishSprite(DisplayDriver& d, int x, int y, bool right) {
  d.setColor(UIColor::window_bkg);

  if (right) {
    // Fill the rounded body interior.
    for (int yy = -5; yy <= 5; yy++) {
      int inset = 0;

      if (yy == -5 || yy == 5) inset = 3;
      else if (yy == -4 || yy == 4) inset = 1;

      fishLine(d,
               x - 7 + inset, y + yy,
               x + 9 - inset, y + yy);
    }

    // Fill forked tail.
    for (int yy = -6; yy <= 6; yy++) {
      int ax = abs(yy);
      int left = x - 14;
      int rightEdge = x - 8 - (ax / 3);
      fishLine(d, left, y + yy, rightEdge, y + yy);
    }

    // Dorsal fin.
    for (int yy = -9; yy <= -6; yy++) {
      int half = yy + 9;
      fishLine(d,
               x - 1 - half,
               y + yy,
               x - 1 + half,
               y + yy);
    }

    // Lower fin.
    for (int yy = 6; yy <= 9; yy++) {
      int half = 9 - yy;
      fishLine(d,
               x - 1 - half,
               y + yy,
               x + 2 + half,
               y + yy);
    }

  } else {
    // Mirrored body.
    for (int yy = -5; yy <= 5; yy++) {
      int inset = 0;

      if (yy == -5 || yy == 5) inset = 3;
      else if (yy == -4 || yy == 4) inset = 1;

      fishLine(d,
               x - 9 + inset, y + yy,
               x + 7 - inset, y + yy);
    }

    // Mirrored tail.
    for (int yy = -6; yy <= 6; yy++) {
      int ax = abs(yy);
      int leftEdge = x + 8 + (ax / 3);
      fishLine(d,
               leftEdge, y + yy,
               x + 14, y + yy);
    }

    // Dorsal fin.
    for (int yy = -9; yy <= -6; yy++) {
      int half = yy + 9;
      fishLine(d,
               x + 1 - half,
               y + yy,
               x + 1 + half,
               y + yy);
    }

    // Lower fin.
    for (int yy = 6; yy <= 9; yy++) {
      int half = 9 - yy;
      fishLine(d,
               x - 2 - half,
               y + yy,
               x + 1 + half,
               y + yy);
    }
  }
}

static void drawAdultFishSprite(DisplayDriver& display, int x, int y, bool right,
                               const LoRaFishAppearance& appearance) {
  // V0.3.1: recognisable aquarium fish designed for the real monochrome OLED.
  // Approx. 29x17 pixels. Mostly outline/detail rather than one solid blob.
  const ColorVal bodyColor=loRaFishColorValue(appearance.body);
  const ColorVal scalesColor=loRaFishColorValue(appearance.scales);
  const ColorVal eyesColor=loRaFishColorValue(appearance.eyes);
  display.setColor(UIColor::primary_txt);

    // Clear everything behind the actual fish silhouette first.
  maskAdultFishSprite(display, x, y, right);

  // Now draw the fish normally.
  display.setColor(bodyColor);

  if (right) {
    // Forked tail.
    fishLine(display, x-8, y,   x-14, y-6);
    fishLine(display, x-14,y-6, x-12, y);
    fishLine(display, x-12,y,   x-14, y+6);
    fishLine(display, x-14,y+6, x-8,  y+2);

    // Rounded body outline.
    fishLine(display, x-8,y-2, x-5,y-5);
    fishLine(display, x-5,y-5, x+3,y-6);
    fishLine(display, x+3,y-6, x+8,y-4);
    fishLine(display, x+8,y-4, x+11,y-1);
    fishLine(display, x+11,y-1,x+11,y+2);
    fishLine(display, x+11,y+2,x+7,y+5);
    fishLine(display, x+7,y+5, x-3,y+6);
    fishLine(display, x-3,y+6, x-8,y+2);

    // Head/gill gives the fish a face rather than a rectangle.
    fishLine(display, x+5,y-4, x+5,y+4);
    display.setColor(eyesColor);
    display.fillRect(x+7,y-1,2,2);

    // Scales / body texture.
    display.setColor(scalesColor);
    fishPixel(display, x-4,y-2);
    fishPixel(display, x-1,y-3);
    fishPixel(display, x+2,y-2);
    fishPixel(display, x-5,y+1);
    fishPixel(display, x-2,y+2);
    fishPixel(display, x+1,y+1);
    fishPixel(display, x+3,y+3);

    // Dorsal fin and lower fin.
    display.setColor(bodyColor);
    fishLine(display, x-4,y-5, x-1,y-9);
    fishLine(display, x-1,y-9, x+3,y-6);
    fishLine(display, x-1,y+6, x+2,y+9);
    fishLine(display, x+2,y+9, x+4,y+5);

    // Small mouth.
    fishPixel(display, x+12,y+1);

  } else {
    // Mirrored left-facing fish.
    fishLine(display, x+8, y,   x+14, y-6);
    fishLine(display, x+14,y-6, x+12, y);
    fishLine(display, x+12,y,   x+14, y+6);
    fishLine(display, x+14,y+6, x+8,  y+2);

    fishLine(display, x+8,y-2, x+5,y-5);
    fishLine(display, x+5,y-5, x-3,y-6);
    fishLine(display, x-3,y-6, x-8,y-4);
    fishLine(display, x-8,y-4, x-11,y-1);
    fishLine(display, x-11,y-1,x-11,y+2);
    fishLine(display, x-11,y+2,x-7,y+5);
    fishLine(display, x-7,y+5, x+3,y+6);
    fishLine(display, x+3,y+6, x+8,y+2);

    fishLine(display, x-5,y-4, x-5,y+4);
    display.setColor(eyesColor);
    display.fillRect(x-9,y-1,2,2);

    display.setColor(scalesColor);
    fishPixel(display, x+4,y-2);
    fishPixel(display, x+1,y-3);
    fishPixel(display, x-2,y-2);
    fishPixel(display, x+5,y+1);
    fishPixel(display, x+2,y+2);
    fishPixel(display, x-1,y+1);
    fishPixel(display, x-3,y+3);

    display.setColor(bodyColor);
    fishLine(display, x+4,y-5, x+1,y-9);
    fishLine(display, x+1,y-9, x-3,y-6);
    fishLine(display, x+1,y+6, x-2,y+9);
    fishLine(display, x-2,y+9, x-4,y+5);

    fishPixel(display, x-12,y+1);
  }

  display.setColor(UIColor::primary_txt);
}
// Blend RGB565 channels independently; weights are eighths of genetic colour.
// Presentation only: never modify the stored/wire alleles (including H1).
static ColorVal loRaFishJuvenileTint(uint8_t allele, unsigned weight) {
  const ColorVal color=loRaFishColorValue(allele);
  if (!LoRaFishColour::valid(allele) || allele==LORAFISH_MONOCHROME_COLOR)
    return color;
  const ColorVal ivory=0xFFBC;
  const unsigned r=(((color>>11)&31)*weight+((ivory>>11)&31)*(8-weight)+4)/8;
  const unsigned g=(((color>>5)&63)*weight+((ivory>>5)&63)*(8-weight)+4)/8;
  const unsigned b=((color&31)*weight+(ivory&31)*(8-weight)+4)/8;
  return (ColorVal)((r<<11)|(g<<5)|b);
}

static bool drawJuvenileColourSprite(DisplayDriver& d,int x,int y,bool right,
                                    bool young,const LoRaFishAppearance& appearance) {
  // Keep OLEDs, fully Mono fish, guest pixel-tint and the white return flash
  // on their existing rendering path. Eyes alone do not colour the body.
  const bool bodyGene=LoRaFishColour::valid(appearance.body) && appearance.body!=LORAFISH_MONOCHROME_COLOR;
  const bool scaleGene=LoRaFishColour::valid(appearance.scales) && appearance.scales!=LORAFISH_MONOCHROME_COLOR;
  const bool eyeGene=LoRaFishColour::valid(appearance.eyes) && appearance.eyes!=LORAFISH_MONOCHROME_COLOR;
  if (!loRaFishColorDisplay || appearance.body==0xFF ||
      (!bodyGene && !scaleGene && !eyeGene)) return false;

  const ColorVal body=loRaFishJuvenileTint(appearance.body,young ? 5 : 2);
  const ColorVal fins=loRaFishJuvenileTint(young ? appearance.scales : appearance.body,
                                         young ? 6 : 5);
  // Neutral ink surrounds pale fills even on Paper; a Mono black body instead
  // gets a light eye/border. Eye genetics first express in the adult sprite.
  const unsigned light=((body>>11)&31)*299*2+((body>>5)&63)*587+(body&31)*114*2;
  const ColorVal ink=light>=31500 ? 0x2104 : 0xDEFB;
  const int rear=young ? -6 : -3, tail=young ? -11 : -8;
  const int half=young ? 3 : 2, tailHalf=young ? 5 : 4;
  const int front=young ? 5 : 3;
  // All regions use the same body-local coordinates, including on turns.
  auto line=[&](int ax,int ay,int bx,int by) {
    fishLine(d,x+(right ? ax : -ax),y+ay,x+(right ? bx : -bx),y+by);
  };
  auto rect=[&](int ax,int ay,int w,int h) {
    d.fillRect(x+(right ? ax : -ax-w+1),y+ay,w,h);
  };
  d.setColor(UIColor::window_bkg);
  for (int i=-tailHalf;i<=tailHalf;++i) line(tail,i,rear,0);
  if (young) {
    for (int i=0;i<=3;++i) line(-1,-3,1,-6+i);
    for (int i=0;i<=2;++i) line(-1,3,1,5-i);
  }
  d.setColor(fins);
  line(rear,0,tail,-tailHalf);
  line(tail,-tailHalf,tail,tailHalf);
  line(tail,tailHalf,rear,0);
  if (young) {
    line(-1,-3,1,-6);
    line(-1,3,1,5);
  }
  d.setColor(body);
  rect(rear,-half,front-rear+1,half*2+1);
  rect(front+1,-1,2,3);
  d.setColor(ink);
  line(rear,-half,front,-half);
  line(rear,half,front,half);
  line(rear,-half,rear,half);
  line(front,-half,front,-1);
  line(front,1,front,half);
  line(front+1,-1,front+2,-1);
  line(front+1,1,front+2,1);
  line(front+2,-1,front+2,1);
  line(young ? 3 : 2,-1,young ? 3 : 2,-1);
  d.setColor(UIColor::primary_txt);
  return true;
}

static void drawFryFishSprite(DisplayDriver& d, int x, int y, bool right,
                             const LoRaFishAppearance& appearance) {
  if (drawJuvenileColourSprite(d,x,y,right,false,appearance)) return;
  const ColorVal bodyColor=loRaFishColorValue(appearance.body);
  const ColorVal scalesColor=loRaFishColorValue(appearance.scales);
  const ColorVal eyesColor=loRaFishColorValue(appearance.eyes);
  // Opaque mask
  d.setColor(UIColor::window_bkg);

  if (right) {
    // Tail interior
    for (int i = 0; i <= 4; i++) {
      fishLine(d, x-8, y-i, x-3, y);
      fishLine(d, x-8, y+i, x-3, y);
    }

    // Body/head
    d.fillRect(x-3, y-2, 9, 5);

  } else {
    for (int i = 0; i <= 4; i++) {
      fishLine(d, x+8, y-i, x+3, y);
      fishLine(d, x+8, y+i, x+3, y);
    }

    d.fillRect(x-6, y-2, 9, 5);
  }


  
  d.setColor(bodyColor);

  // Tiny fry: small body with a proportionally large tail.
  if (right) {
    fishLine(d,x-3,y,   x-8,y-4);
    fishLine(d,x-3,y,   x-8,y+4);
    fishLine(d,x-8,y-4, x-8,y+4);
    d.fillRect(x-3,y-2,7,5);
    d.fillRect(x+4,y-1,2,3);
    d.setColor(scalesColor);
    fishPixel(d,x-1,y+1);
    d.setColor(eyesColor);
    fishPixel(d,x+2,y-1);
  } else {
    fishLine(d,x+3,y,   x+8,y-4);
    fishLine(d,x+3,y,   x+8,y+4);
    fishLine(d,x+8,y-4, x+8,y+4);
    d.fillRect(x-4,y-2,7,5);
    d.fillRect(x-6,y-1,2,3);
    d.setColor(scalesColor);
    fishPixel(d,x+1,y+1);
    d.setColor(eyesColor);
    fishPixel(d,x-3,y-1);
  }
}

static void drawYoungFishSprite(DisplayDriver& d, int x, int y, bool right,
                               const LoRaFishAppearance& appearance) {
  if (drawJuvenileColourSprite(d,x,y,right,true,appearance)) return;
  const ColorVal bodyColor=loRaFishColorValue(appearance.body);
  const ColorVal scalesColor=loRaFishColorValue(appearance.scales);
  const ColorVal eyesColor=loRaFishColorValue(appearance.eyes);

 // Opaque mask
  d.setColor(UIColor::window_bkg);

  if (right) {
    // Tail
    for (int i = 0; i <= 5; i++) {
      fishLine(d, x-11, y-i, x-6, y);
      fishLine(d, x-11, y+i, x-6, y);
    }

    // Body/head
    d.fillRect(x-6, y-3, 14, 7);

    // Dorsal and lower fins
    for (int i = 0; i <= 3; i++)
      fishLine(d, x-1, y-3, x+1, y-6+i);

    for (int i = 0; i <= 2; i++)
      fishLine(d, x-1, y+3, x+1, y+5-i);

  } else {
    for (int i = 0; i <= 5; i++) {
      fishLine(d, x+11, y-i, x+6, y);
      fishLine(d, x+11, y+i, x+6, y);
    }

    d.fillRect(x-8, y-3, 14, 7);

    for (int i = 0; i <= 3; i++)
      fishLine(d, x+1, y-3, x-1, y-6+i);

    for (int i = 0; i <= 2; i++)
      fishLine(d, x+1, y+3, x-1, y+5-i);
  }



  d.setColor(bodyColor);

  // Juvenile: longer/slimmer than fry with its first proper dorsal fin.
  if (right) {
    fishLine(d,x-6,y,    x-11,y-5);
    fishLine(d,x-6,y,    x-11,y+5);
    fishLine(d,x-11,y-5, x-11,y+5);
    d.fillRect(x-6,y-3,12,7);
    d.fillRect(x+6,y-1,2,3);
    fishLine(d,x-1,y-3, x+1,y-6);
    fishLine(d,x-1,y+3, x+1,y+5);
    d.setColor(scalesColor);
    fishPixel(d,x-2,y+1);
    fishPixel(d,x+1,y+2);
    d.setColor(eyesColor);
    fishPixel(d,x+4,y-1);
  } else {
    fishLine(d,x+6,y,    x+11,y-5);
    fishLine(d,x+6,y,    x+11,y+5);
    fishLine(d,x+11,y-5, x+11,y+5);
    d.fillRect(x-6,y-3,12,7);
    d.fillRect(x-8,y-1,2,3);
    fishLine(d,x+1,y-3, x-1,y-6);
    fishLine(d,x+1,y+3, x-1,y+5);
    d.setColor(scalesColor);
    fishPixel(d,x+2,y+1);
    fishPixel(d,x-1,y+2);
    d.setColor(eyesColor);
    fishPixel(d,x-5,y-1);
  }
}

static void drawElderFishSprite(DisplayDriver& d, int x, int y, bool right,
                               const LoRaFishAppearance& appearance) {
  const ColorVal bodyColor=loRaFishColorValue(appearance.body);
  d.setColor(UIColor::window_bkg);

  if (right) {
    for (int i = 0; i < 3; i++) {
      fishLine(d,x-14,y-6+i, x-17,y-8+i);
      fishLine(d,x-14,y+6-i, x-17,y+8-i);
      fishLine(d,x-1+i,y-9,  x-3+i,y-11);
    }
  } else {
    for (int i = 0; i < 3; i++) {
      fishLine(d,x+14,y-6+i, x+17,y-8+i);
      fishLine(d,x+14,y+6-i, x+17,y+8-i);
      fishLine(d,x+1-i,y-9,  x+3-i,y-11);
    }
  }

  // Keep the known-good adult fish, then add longer flowing fins.
  drawAdultFishSprite(d,x,y,right,appearance);
  d.setColor(bodyColor);

  if (right) {
    fishLine(d,x-14,y-6, x-17,y-8);
    fishLine(d,x-14,y+6, x-17,y+8);
    fishLine(d,x-1,y-9,  x-3,y-11);
  } else {
    fishLine(d,x+14,y-6, x+17,y-8);
    fishLine(d,x+14,y+6, x+17,y+8);
    fishLine(d,x+1,y-9,  x+3,y-11);
  }
}

// Cardputer-only lightweight 2.5D effects. Other boards compile none of this.
#if defined(LORAFISH_CARDPUTER_25D)
#if defined(LORAFISH_TALL_TANK)
// LilyGo T-Watch S3: on the tall aquarium canvas, draw the scenery over the
// whole tank with no rows moved (see TWatchS3TankView).
#define LORAFISH_SCENERY_CANVAS(d) (&(d) == &tank_display ? (DisplayDriver&)tank_scenery_display : (d))
#else
#define LORAFISH_SCENERY_CANVAS(d) (d)
#endif
static void drawCardputerFishDepth(DisplayDriver& d,int x,int y,bool right,uint8_t stage,
                                  const LoRaFishAppearance& appearance) {
  const int radius = stage==0 ? 5 : stage==1 ? 7 : stage==3 ? 11 : 9;
  const ColorVal base=stage<2 && loRaFishColorDisplay && appearance.body!=0xFF
      ? loRaFishJuvenileTint(stage==0 ? appearance.body : appearance.scales,stage==0 ? 5 : 6)
      : loRaFishColorValue(appearance.body);
  // A soft dark silhouette under the original sprite, preserving its distinctive details.
  d.setColor(0x0125);
  for(int yy=-radius/2;yy<=radius/2;yy++) {
    const int inset=abs(yy)/2;
    d.fillRect(x-radius+inset+1,y+yy+2,(radius-inset)*2,1);
  }
  // Light-catching upper contour and animated fin glint.
  d.setColor(0xCFFF);
  d.fillRect(x-radius/2,y-radius/2-1,radius,1);
  d.setColor(base);
  const int sway=(millis()/220UL)%3;
  d.fillRect(x+(right ? -radius-5 : radius+3),y-2+sway,2,3);
}

static void drawCardputerTankDepth(DisplayDriver& d) {
  const int w=d.width(),h=d.height();
  // Horizontal bands are deliberately cheap on the ESP32-S3's display driver.
  static const ColorVal water[]={0x010B,0x012D,0x014F,0x0170,0x0190,0x01B0,0x01D0,0x01EF};
  const int top=17,bottom=h-17,span=bottom-top;
  for(int i=0;i<8;i++) {
    int y0=top+(span*i)/8, y1=top+(span*(i+1))/8;
    d.setColor(water[i]); d.fillRect(0,y0,w,y1-y0);
  }
  // Surface shafts of light, offset in successive bands for depth.
  d.setColor(0x2B75);
  for(int i=0;i<5;i++) {
    int x=18+i*48;
    fishLine(d,x,18,x-13,39);
    fishLine(d,x+3,18,x-10,39);
  }
  // Far-off reef silhouettes.
  d.setColor(0x0147);
  for(int i=0;i<7;i++) {
    int x=i*43-12, y=h-31+(i%3)*3;
    d.fillRect(x,y,30,h-18-y);
    d.fillRect(x+8,y-5,12,6);
  }
  // Perspective sand layers and glints.
  d.setColor(0x6328); d.fillRect(0,h-23,w,6);
  d.setColor(0x9C4B); d.fillRect(0,h-18,w,3);
  d.setColor(0xDDAF); d.fillRect(0,h-15,w,1);
  // Parallax seaweed: stems sway gently with millis(), no buffers/allocations.
  for(int i=0;i<7;i++) {
    int x=8+i*37, base=h-24, tall=13+(i%3)*5;
    int sway=(int)((millis()/480UL+i*3)%5)-2;
    d.setColor((i%2)?0x03C8:0x05A8);
    fishLine(d,x,base,x+sway,base-tall);
    fishLine(d,x+2,base,x+5-sway,base-tall+5);
  }
  // Tiny rising particles add depth without expensive alpha blending.
  d.setColor(0x6DBB);
  for(int i=0;i<8;i++) {
    int x=9+i*29, y=20+((i*17+millis()/190UL)%(unsigned)(span>1?span:1));
    d.fillRect(x,y,1,1);
  }
}
#endif

static void drawFishSpriteForStage(DisplayDriver& d,int x,int y,bool right,uint8_t stage,
                                  const LoRaFishAppearance& appearance,uint16_t species=0) {
#if LORAGOTCHI_SPECIES_EDITION
  species=LoRaFishSpecies::renderId(species);
#if !LORAGOTCHI_AIR_EDITION
  if (!LoRaFishSpecies::waterKnown(species)) species=0;
#endif
#if defined(LORAFISH_P4_AQUARIUM)
  // Meck-P4: every Water animal, the original fish (0) included, is drawn in
  // the LoRagotchi-Aquarium style, with the same colours and juvenile tints
  // the pixel sprites below would use.
  {
    ColorVal body=loRaFishColorValue(appearance.body), fins=loRaFishColorValue(appearance.scales);
    ColorVal eyes=loRaFishColorValue(appearance.eyes);
    if (stage<2 && loRaFishColorDisplay && appearance.body!=0xFF) {
      body=loRaFishJuvenileTint(appearance.body,stage==0?2:5);
      fins=loRaFishJuvenileTint(stage==0?appearance.body:appearance.scales,stage==0?5:6);
    }
    if (stage<2 || !loRaFishColorDisplay || eyes==body || appearance.eyes==6 || appearance.eyes==7) {
      const unsigned light=((body>>11)&31)*299*2+((body>>5)&63)*587+(body&31)*114*2;
      eyes=loRaFishColorDisplay ? (light>=31500 ? 0x2104 : 0xDEFB) : UIColor::window_bkg;
    }
    if (d.drawCreature(x,y,right,stage,species,body,fins,eyes)) {
      d.setColor(UIColor::primary_txt);
      return;
    }
  }
#endif
  if (species) {
    ColorVal body=loRaFishColorValue(appearance.body), fins=loRaFishColorValue(appearance.scales);
    ColorVal eyes=loRaFishColorValue(appearance.eyes);
    if (stage<2 && loRaFishColorDisplay && appearance.body!=0xFF) {
      body=loRaFishJuvenileTint(appearance.body,stage==0?2:5);
      fins=loRaFishJuvenileTint(stage==0?appearance.body:appearance.scales,stage==0?5:6);
    }
    // Neutral juvenile eyes, and contrast when monochrome/tint/alleles coincide.
    if (stage<2 || !loRaFishColorDisplay || eyes==body || appearance.eyes==6 || appearance.eyes==7) {
      const unsigned light=((body>>11)&31)*299*2+((body>>5)&63)*587+(body&31)*114*2;
      eyes=loRaFishColorDisplay ? (light>=31500 ? 0x2104 : 0xDEFB) : UIColor::window_bkg;
    }
#if LORAGOTCHI_AIR_EDITION
    if (LoRaFishSpecies::airKnown(species))
      LoRaFishAirSprite::draw(d,x,y,right,species,stage,(uint32_t)millis(),
          body,fins,eyes,UIColor::window_bkg);
    else
#endif
    LoRaFishWaterSprite::draw(d,x,y,right,species,stage,(uint32_t)millis(),
        body,fins,eyes,UIColor::window_bkg);
    d.setColor(UIColor::primary_txt); return;
  }
#else
  (void)species;
#endif
#if defined(LORAFISH_TDECK_PIXEL_ART)
  // Two-tone pixel shadow and animated sparkle; original evolution sprites
  // and colour genetics remain untouched.
  const int radius=stage==0?6:stage==1?9:stage==2?13:15;
  d.setColor(0x0128);
  d.fillRect(x-radius+2,y+8,radius*2-4,2);
  d.setColor(0x4E1B);
  d.fillRect(x-radius/2,y-radius/2-6,5,2);
#endif
#if defined(LORAFISH_CARDPUTER_25D)
  drawCardputerFishDepth(d,x,y,right,stage,appearance);
#endif
  switch(stage) {
    case 0: drawFryFishSprite(d,x,y,right,appearance); break;
    case 1: drawYoungFishSprite(d,x,y,right,appearance); break;
    case 2: drawAdultFishSprite(d,x,y,right,appearance); break;
    default: drawElderFishSprite(d,x,y,right,appearance); break;
  }
}

static void loRaFishQueueTravelAnimation(LoRaFishTravelAnimation& animation,bool entering,
                                         uint8_t stage,const LoRaFishAppearance& appearance,uint16_t species=0) {
  animation.species=species;
  animation.pending=true;
  animation.active=false;
  animation.entering=entering;
  animation.stage=stage;
  animation.appearance=appearance;
}

static void loRaFishObserveTravelTransitions() {
  // Radio completion, not a sampled animation edge, counts the visit. ARRIVED
  // and RETURN can both be received between two UI ticks at a community tank.
  if (loragotchiDXHome.completedVisit) {
    loragotchiDXHome.completedVisit = false;
    if (loragotchiDXHome.communityVisit) {
      const bool living = !loRaFishNeedsAppearanceSetup && !loRaFishNeedsPetSetup &&
          fish.ageMinutes >= LORAFISH_EGG_MINUTES && fish.ageMinutes < LORAFISH_LIFESPAN_MINUTES;
      loRaFishHappiness.aquarium(living, fish.happiness);
    }
    loragotchiDXHome.communityVisit = false;
    fish.dxVisits++;
    saveLoRaFish();
    printf("[LFG2] DX visit complete, total=%lu\n",(unsigned long)fish.dxVisits);
  }
  const bool homeAway=loragotchiDXHome.away;
  const bool guestPresent=loragotchiDXGuest.present;
  const LoRaFishAppearance guestAppearance=loRaFishGuestRenderAppearance();

  if (!loRaFishTravelStateInitialized) {
    loRaFishLastHomeAway=homeAway;
    loRaFishLastGuestPresent=guestPresent;
    loRaFishLastGuestStage=loragotchiDXGuest.stage;
    loRaFishLastGuestSpecies=loragotchiDXGuest.species;
    if (guestPresent) loRaFishLastGuestAppearance=guestAppearance;
    loRaFishTravelStateInitialized=true;
    return;
  }

  if (homeAway!=loRaFishLastHomeAway) {
    loRaFishQueueTravelAnimation(loRaFishHomeTravelAnimation,!homeAway,fish.evolution,
                                 loRaFishLocalAppearance(),loRaFishSpecies);
    loRaFishLastHomeAway=homeAway;
  }

  if (guestPresent!=loRaFishLastGuestPresent) {
    loRaFishQueueTravelAnimation(loRaFishGuestTravelAnimation,guestPresent,
        guestPresent ? loragotchiDXGuest.stage : loRaFishLastGuestStage,
        guestPresent ? guestAppearance : loRaFishLastGuestAppearance,
        guestPresent ? loragotchiDXGuest.species : loRaFishLastGuestSpecies);
    loRaFishLastGuestPresent=guestPresent;
  }

  if (guestPresent) {
    loRaFishLastGuestStage=loragotchiDXGuest.stage;
    loRaFishLastGuestSpecies=loragotchiDXGuest.species;
    loRaFishLastGuestAppearance=guestAppearance;
  }
}

static void loRaFishBeginTravelAnimation(LoRaFishTravelAnimation& animation,int width,
                                         int targetX,int targetY) {
  if (!animation.pending) return;
  animation.pending=false;
  animation.active=true;
  animation.started=millis();
  animation.startX=animation.entering ? -20 : targetX;
  animation.endX=animation.entering ? targetX : width+20;
  animation.y=targetY;
}

static bool loRaFishDrawTravelAnimation(DisplayDriver& display,
                                        LoRaFishTravelAnimation& animation) {
  if (!animation.active) return false;
  const unsigned long elapsed=millis()-animation.started;
  if (elapsed>=LORAFISH_TRAVEL_ANIMATION_MS) {
    animation.active=false;
    return false;
  }
  const float progress=elapsed/(float)LORAFISH_TRAVEL_ANIMATION_MS;
  const int x=animation.startX+(int)((animation.endX-animation.startX)*progress);
  drawFishSpriteForStage(display,x,animation.y,true,animation.stage,animation.appearance,animation.species);
  return true;
}

static void drawFishSprite(DisplayDriver& d,int x,int y,bool right,
                           const LoRaFishAppearance& appearance) {
  drawFishSpriteForStage(d,x,y,right,fish.evolution,appearance,loRaFishSpecies);
}

static void drawHomeFishSprite(DisplayDriver& display,int x,int y,bool right) {
  if (loragotchiDXReturnedFromMonochrome) {
    loragotchiDXReturnedFromMonochrome=false;
    loRaFishReturnShakeUntil=millis()+2400UL;
  }

  LoRaFishAppearance appearance=loRaFishLocalAppearance();
  if (loRaFishColorDisplay && (long)(loRaFishReturnShakeUntil-millis())>0) {
    const unsigned long phase=millis();
    if ((phase/180UL)&1UL) appearance.body=0xFF;
    x += ((phase/70UL)&1UL) ? 2 : -2;
  }
  drawFishSprite(display,x,y,right,appearance);
}

static void drawLoRaFishHeader(DisplayDriver& display, const char* title,
                               const char* right) {
#if defined(LORAFISH_P4_AQUARIUM)
  if (&display == &tank_display) return;   // Meck-P4's page header is above the tank
#endif
  const int w=display.width();
  display.setColor(UIColor::primary_txt);
  display.setTextSize(1);
  display.setCursor(2,5);
  display.print(title);
  display.drawTextRightAlign(w-2,5,right);

  // Keep the separator visibly clear of the header glyphs.
  display.setColor(UIColor::secondary_txt);
  display.fillRect(2,15,w-4,1);
}

static bool loRaFishBatteryValid = false;
static uint32_t loRaFishBatterySampledAt = 0;
static uint16_t loRaFishBatteryMilliVolts = 0;

static uint16_t loRaFishDisplayBattery(UITask* task) {
  const uint32_t now = millis();
  if (!loRaFishBatteryValid || now - loRaFishBatterySampledAt >= 5000UL) {
    loRaFishBatteryMilliVolts = task->getBattMilliVolts();
    loRaFishBatterySampledAt = now;
    loRaFishBatteryValid = true;
  }
  return loRaFishBatteryMilliVolts;
}

// Compact battery icon immediately to the left of the aquarium clock.
// Uses the same 3.3-4.2 V percentage mapping as the RF monitor.
static void drawLoRaFishTankBattery(DisplayDriver& display, UITask* task,
                                   const char* clockText) {
  if (!task) return;
#if defined(LORAFISH_P4_AQUARIUM)
  if (&display == &tank_display) return;   // Meck-P4's page header shows the battery
#endif
  const int w = display.width();
  const int clockWidth = (int)strlen(clockText) * 6; // default text size 1
  const int x = w - 2 - clockWidth - 21;
  if (x < 0) return;
  const uint16_t mv = loRaFishDisplayBattery(task);
  const int pct = constrain(((int)mv - 3300) * 100 / 900, 0, 100);
  display.setColor(UIColor::primary_txt);
  display.drawRect(x, 5, 15, 8);
  display.fillRect(x + 15, 7, 2, 4);
  if (mv > 0) {
    const int fill = (pct * 11 + 50) / 100;
    if (fill > 0) display.fillRect(x + 2, 7, fill, 4);
  } else {
    display.setCursor(x + 5, 5);
    display.print("?");
  }
}

// LoRagotchi-DX v1.2.0 life art: a stable look per pet (its seed, generation,
// species and colours), cracks that follow the egg time, the final 12-second
// hatch, the Mystery egg mark, and a memorial snapshot of the pet that died.
static uint32_t loRaFishLifeArtKey(bool offspring) {
  if(!offspring && fish.ageMinutes>=LORAFISH_LIFESPAN_MINUTES && loRaFishMemorialCaptured)
    return loRaFishMemorialKey;
  const LoRaFishAppearance a=offspring ? loRaFishEggAppearance : loRaFishLocalAppearance();
  return LoRaFishLifeArt::identity(loRaFishMysterySeed,loRaFishGeneration,
      offspring ? loRaFishEggSpecies : loRaFishSpecies,a.body,a.scales,a.eyes);
}

static void drawLoRaFishEggSprite(DisplayDriver& display,int centerX,int topY) {
  const bool offspring=fish.ageMinutes>=LORAFISH_LIFESPAN_MINUTES;
  const uint32_t key=loRaFishLifeArtKey(offspring);
  const unsigned progress=LoRaFishLifeArt::progress(fish.ageMinutes,
      offspring ? LORAFISH_LIFESPAN_MINUTES : 0,LORAFISH_EGG_MINUTES);
  const bool mystery=!offspring && loRaFishMysterySelected;
  ColorVal shell=loRaFishColorDisplay ? LoRaFishColour::rgb565(8+key%240) : UIColor::window_bkg;
  if(shell==UIColor::primary_txt) shell=UIColor::window_bkg;
  // The final 12 seconds are a distinct, frame-driven hatch sequence.
  // Only the active egg uses this; memorial/pending eggs retain normal art.
  const uint32_t elapsedMs=millis()-fishLastMinute;
  const uint32_t remainingMs=(!offspring && fish.ageMinutes<LORAFISH_EGG_MINUTES)
      ? (LORAFISH_EGG_MINUTES-fish.ageMinutes)*60000UL -
          (elapsedMs<60000UL ? elapsedMs : 60000UL) : 60000UL;
  const bool opening=!offspring && remainingMs<=12000UL;
  const unsigned hatchPhase=opening ? (unsigned)((12000UL-remainingMs)/2400UL) : 0;
  // Meck-P4: the smooth egg (LoRaFishAquariumArt).
  if (display.drawEgg(centerX,topY,(uint16_t)shell,progress,mystery,opening ? (int)hatchPhase : -1)) return;
  const uint32_t frameMs=(uint32_t)millis();
  auto eggPixel=[&](int x,int y,unsigned role) {
    // Dark ink on the bright shell; outline/glitter use theme foreground.
    display.setColor(role==0 ? shell : role==2 ? UIColor::primary_txt :
        loRaFishColorDisplay ? (shell==UIColor::window_bkg ? UIColor::primary_txt : 0) : UIColor::primary_txt);
    display.fillRect(x,y,1,1);
  };
  if(opening) LoRaFishLifeArt::hatch(eggPixel,centerX,topY,hatchPhase,frameMs);
  else LoRaFishLifeArt::egg(eggPixel,centerX,topY,key,progress,frameMs,mystery);
}

static void drawLoRaFishMemorialSprite(DisplayDriver& display,int centerX) {
  const LoRaFishAppearance a={loRaFishMemorialScales,loRaFishMemorialBody,0};
  const uint32_t key=loRaFishLifeArtKey(false);
  ColorVal fill=loRaFishColorDisplay ? loRaFishColorValue(a.body) : UIColor::window_bkg;
  if(fill==UIColor::primary_txt) fill=UIColor::window_bkg;
  const ColorVal ink=loRaFishColorDisplay && fill!=UIColor::window_bkg ? 0 : UIColor::primary_txt;
  ColorVal ornament=loRaFishColorValue(a.scales);
  if(ornament==fill) ornament=UIColor::primary_txt;
  // Meck-P4: the smooth memorial stone (LoRaFishAquariumArt).
  if (display.drawMemorial(centerX,22,key%3,(uint16_t)ornament)) return;
  LoRaFishLifeArt::memorial([&](int x,int y,unsigned role) {
    display.setColor(role==0 ? fill : role==2 ? ornament : ink);
    display.fillRect(x,y,1,1);
  },centerX,22,key%3);
}

static void drawLoRaFishTankStatusBar(DisplayDriver& display,const char* stage,UITask* task) {
  char packetCount[8];
  const uint32_t packets=lorafish_rf_sample_seq;
  if (packets<10000UL) {
    snprintf(packetCount,sizeof(packetCount),"%lu",(unsigned long)packets);
  } else if (packets<1000000UL) {
    snprintf(packetCount,sizeof(packetCount),"%luk",(unsigned long)(packets/1000UL));
  } else {
    snprintf(packetCount,sizeof(packetCount),"%luM",(unsigned long)(packets/1000000UL));
  }
  const int unread=max(0,task->getMsgCount());
  const char* pendingEgg=loRaFishPendingEgg ? "0 " : "";
  char status[40];
  snprintf(status,sizeof(status),"%s%s PKT:%s UNR:%d",pendingEgg,stage,packetCount,unread);
  if (display.getTextWidth(status)>display.width()-4)
    snprintf(status,sizeof(status),"%s%s P:%s U:%d",pendingEgg,stage,packetCount,unread);
  display.setColor(UIColor::secondary_txt);
  display.drawTextCentered(display.width()/2,display.height()-9,status);
}

static void drawLoRaFishEgg(DisplayDriver& display,UITask* task) {
  const int w=display.width(), h=display.height();
  char tb[8],db[24]; loRaFishClock(tb,sizeof(tb),db,sizeof(db));
  drawLoRaFishHeader(display,loRaFishDisplayName(),tb);
  drawLoRaFishTankBattery(display,task,tb);
  drawLoRaFishEggSprite(display,w/2,24);
  display.fillRect(2,h-15,w-4,1);
#if defined(LORAFISH_TALL_TANK)
  // LilyGo T-Watch S3: hatching countdown in the tall tank, above the footer line.
  {
    const long msLeft=(long)(LORAFISH_EGG_MINUTES-fish.ageMinutes)*60000L-(long)(millis()-fishLastMinute);
    if (msLeft>0) {
      const long secsLeft=(msLeft+999)/1000;
      char countdown[24];
      snprintf(countdown,sizeof(countdown),"HATCHING IN %ld:%02ld",secsLeft/60,secsLeft%60);
      display.setColor(UIColor::secondary_txt);
      display.drawTextCentered(w/2,h-25,countdown);
    }
  }
#endif
  drawLoRaFishTankStatusBar(display,"0",task);
}

static void drawLoRaFishMemorial(DisplayDriver& display) {
  const int w=display.width(), h=display.height();
  drawLoRaFishHeader(display,loRaFishDisplayName(),"REST");
  display.setColor(UIColor::primary_txt);
  if (loRaFishPendingEgg) {
    const int side=(loRaFishLifeArtKey(false)&1) ? 1 : -1;
    drawLoRaFishMemorialSprite(display,w/2-side*18);
    drawLoRaFishEggSprite(display,w/2+side*18,27);
  } else {
    drawLoRaFishMemorialSprite(display,w/2);
  }
  display.setColor(UIColor::secondary_txt);
  display.fillRect(2,h-15,w-4,1);
  if (loRaFishPendingEgg) {
    char generation[24];
    const uint16_t nextGeneration=loRaFishGeneration<65535 ? loRaFishGeneration+1 : 65535;
    snprintf(generation,sizeof(generation),"GEN %u HATCHING",(unsigned)nextGeneration);
    display.drawTextCentered(w/2,h-9,generation);
  } else {
    display.drawTextCentered(w/2,h-9,"Long press reset in OPTIONS");
  }
}

static const char* loRaFishOptionLabel(LoRaFishOption option) {
  static const char* labels[] = {"Send Advert", "Guess Game", "Breed with visitor", "Reset Pet",
      "Display", "Sound", "Schedule and Time", "Range Check", "GNSS Monitor", "Send visitor home"};   // Meck-P4: RF row = Range Check
  return labels[static_cast<uint8_t>(option)];
}

static void drawLoRaFishMenuHint(DisplayDriver& display) {
  display.setColor(UIColor::secondary_txt);
#if defined(LORAFISH_WATCH_TOUCH)
  // LilyGo T-Watch S3: the footer already shows the taps; only hold needs a hint.
  display.drawTextCentered(display.width()/2, 56, "LONG HOLD:SELECT");
#elif defined(WIO_TRACKER_L1)
  display.drawTextCentered(display.width()/2, 56, "CENTER:OK MENU:BACK");
#else
  display.drawTextCentered(display.width()/2, 56, "1:NEXT 2:BACK L:OK");
#endif
}

static void drawLoRaFishValuePicker(DisplayDriver& display) {
  const int w = display.width();
  const uint8_t value = loRaFishValuePicker.value();
  const auto setting = loRaFishValuePicker.key();
  static const char* titles[] = {"FIRMWARE THEME", "BRIGHTNESS", "GAME RENDERING",
      "ACCENT", "BODY", "EYES", "SLEEP HOUR", "WAKE HOUR", "UTC OFFSET",
      "AWAKE TIMEOUT", "ASLEEP TIMEOUT", "DIM AFTER", "VOLUME", "WAKE ALARM",
      "SLEEP CUE", "MESSAGE TONE", "SCREEN COLOUR", "SPECIES"};
  char valueText[24];
  const char* text = valueText;
  switch (setting) {
    case LoRaFishSetting::Species: text = value==0 ? "Mystery egg" : LoRaFishSpecies::label(LoRaFishSpecies::selectionId(value-1)); break;
    case LoRaFishSetting::Theme: text = loRaFishThemes[value].name; break;
    case LoRaFishSetting::Brightness: text = loRaFishBrightnessNames[value]; break;
    case LoRaFishSetting::Rendering: text = value ? "Simulation" : "Smooth"; break;
    case LoRaFishSetting::Scales:
    case LoRaFishSetting::Body:
    case LoRaFishSetting::Eyes: text = loRaFishColorNames[value]; break;
    case LoRaFishSetting::SleepHour:
    case LoRaFishSetting::WakeHour: snprintf(valueText, sizeof(valueText), "%02u:00", value); break;
    case LoRaFishSetting::UtcOffset: {
      const int minutes = (int(value) - 48) * 15;
      snprintf(valueText, sizeof(valueText), "UTC%c%02d:%02d", minutes < 0 ? '-' : '+',
               abs(minutes)/60, abs(minutes)%60);
      break;
    }
    case LoRaFishSetting::TimeoutAwake:
    case LoRaFishSetting::TimeoutAsleep: text = loRaFishTimeoutShortNames[value]; break;
    case LoRaFishSetting::DimAfter: text = loRaFishAlwaysOnDimNames[value]; break;
    case LoRaFishSetting::Volume: text = loRaFishVolumeNames[value]; break;
    case LoRaFishSetting::WakeSound: text = loRaFishWakeSoundNames[value]; break;
    case LoRaFishSetting::SleepSound: text = loRaFishSleepSoundNames[value]; break;
    case LoRaFishSetting::MessageSound: text = loRaFishMessageSoundNames[value]; break;
    case LoRaFishSetting::MonoDisplayColour: text = loRaFishMonoDisplayColourNames[value]; break;
  }
  drawLoRaFishHeader(display, titles[static_cast<uint8_t>(setting)], "");
  display.setColor(UIColor::primary_txt);
  display.drawTextCentered(w/2, 27, text);
  display.setColor(UIColor::secondary_txt);
#if defined(WIO_TRACKER_L1)
  display.drawTextCentered(w/2, 42, "Center to save");
#else
  display.drawTextCentered(w/2, 42, "Hold to save");
#endif
  drawLoRaFishMenuHint(display);
}

#if defined(LORAFISH_NO_GNSS_PAGE) || defined(LORAFISH_WATCH_TOUCH)
// LilyGo T-Watch S3: rows the watch leaves out of Options. It has no GNSS
// receiver, so the GNSS Monitor row is filtered out. LoRaFishOptions itself is
// unchanged, so every other board keeps its full list.
static bool loRaFishWatchHidesOption(LoRaFishOption option) {
#if defined(LORAFISH_NO_GNSS_PAGE)
  // Meck: GNSS monitor is left out (Meck has its own), and the Guess game, as
  // in the earlier Meck fish builds. The RF row opens Range Check on Meck-P4.
  return option == LoRaFishOption::GNSS || option == LoRaFishOption::Guess ||
         (s_watchDriving && option == LoRaFishOption::RF);   // Meck Garmin: no Range Check
#else
  (void)option;
  return false;
#endif
}

// Move the Options highlight one row forward or back, stepping over hidden rows.
static void loRaFishWatchStepOption(bool previous) {
  const bool breed = loRaFishCanBreed();
  const uint8_t count = loRaFishOptionCount();
  uint8_t row = LoRaFishOptions::index(loRaFishOption, loRaFishHasSound, breed, loragotchiDXGuest.present);
  for (uint8_t tries = 0; tries < count; ++tries) {
    row = (row + (previous ? count - 1 : 1)) % count;
    const auto option = LoRaFishOptions::at(row, loRaFishHasSound, breed, loragotchiDXGuest.present);
    if (!loRaFishWatchHidesOption(option)) {
      loRaFishOption = option;
      return;
    }
  }
}
#endif

#if defined(LORAFISH_NO_GNSS_PAGE)
// LilyGo T-Watch S3: the Options list drawn without the hidden rows.
static void drawLoRaFishWatchOptions(DisplayDriver& display) {
  const bool breed = loRaFishCanBreed();
  if (!LoRaFishOptions::available(loRaFishOption, loRaFishHasSound, breed, loragotchiDXGuest.present) ||
      loRaFishWatchHidesOption(loRaFishOption))
    loRaFishOption = LoRaFishOption::Advert;
  LoRaFishOption rows[static_cast<uint8_t>(LoRaFishOption::Count)];
  uint8_t count = 0, selected = 0;
  for (uint8_t row = 0; row < loRaFishOptionCount() && count < static_cast<uint8_t>(LoRaFishOption::Count); ++row) {
    const auto option = LoRaFishOptions::at(row, loRaFishHasSound, breed, loragotchiDXGuest.present);
    if (loRaFishWatchHidesOption(option)) continue;
    if (option == loRaFishOption) selected = count;
    rows[count++] = option;
  }
  const uint8_t first = selected > 3 ? selected - 3 : 0;
  drawLoRaFishHeader(display, "OPTIONS", "");
  display.setColor(UIColor::primary_txt);
  for (uint8_t row = 0; row < 4 && first + row < count; ++row) {
    const auto option = rows[first + row];
    char line[24];
    snprintf(line, sizeof(line), "%c %s", option == loRaFishOption ? '>' : ' ', loRaFishOptionLabel(option));
    display.setCursor(3, 18 + row*9);
    display.print(line);
  }
#if defined(LORAFISH_WATCH_TOUCH)
  display.setColor(UIColor::secondary_txt);
  display.drawTextCentered(display.width()/2, 56, "LONG HOLD:OPEN");
#else
  drawLoRaFishMenuHint(display);
#endif
}
#endif

static void drawLoRaFishOptions(DisplayDriver& display, UITask* task) {
#if defined(LORAFISH_NO_GNSS_PAGE)
  // LilyGo T-Watch S3: same list with the GNSS row filtered out.
  drawLoRaFishWatchOptions(display);
#else
  const bool breed = loRaFishCanBreed();
  if (!LoRaFishOptions::available(loRaFishOption, loRaFishHasSound, breed, loragotchiDXGuest.present))
    loRaFishOption = LoRaFishOption::Advert;
  const uint8_t selected = LoRaFishOptions::index(loRaFishOption, loRaFishHasSound, breed, loragotchiDXGuest.present);
  const uint8_t count = loRaFishOptionCount();
  const uint8_t first = selected > 3 ? selected - 3 : 0;
  drawLoRaFishHeader(display, "OPTIONS", "");
  display.setColor(UIColor::primary_txt);
  for (uint8_t row = 0; row < 4 && first + row < count; ++row) {
    const auto option = LoRaFishOptions::at(first + row, loRaFishHasSound, breed, loragotchiDXGuest.present);
    char line[24];
    snprintf(line, sizeof(line), "%c %s", option == loRaFishOption ? '>' : ' ', loRaFishOptionLabel(option));
    display.setCursor(3, 18 + row*9);
    display.print(line);
  }
  drawLoRaFishMenuHint(display);
#endif
}

static void closeLoRaFishAdvertMenu() {
  loRaFishAdvertMenu.close();
  returnToLoRaFishOptions(LoRaFishOption::Advert);
}

static void drawLoRaFishAdvertMenu(DisplayDriver& display) {
  const int w = display.width();
  drawLoRaFishHeader(display, "SEND ADVERT", "");
  display.setColor(UIColor::primary_txt);
  static const char* labels[] = {"Local (zero-hop)", "Flood (multi-hop)", "Back"};
  for (uint8_t row = 0; row < 3; row++) {
    char line[24];
    snprintf(line, sizeof(line), "%c %s",
             row == static_cast<uint8_t>(loRaFishAdvertMenu.selected()) ? '>' : ' ', labels[row]);
    display.setCursor(3, 18 + row * 11);
    display.print(line);
  }
  display.setColor(UIColor::secondary_txt);
  drawLoRaFishMenuHint(display);
}

static void cancelLoRaFishReset() {
  loRaFishResetConfirmation.cancel();
  returnToLoRaFishOptions(LoRaFishOption::Reset);
}

static void drawLoRaFishResetConfirmation(DisplayDriver& display) {
  const int w = display.width();
  drawLoRaFishHeader(display, "Start a new egg?", "");
  display.setColor(UIColor::primary_txt);
  display.drawTextCentered(w/2, 17, "Pet progress & eggs");
  display.drawTextCentered(w/2, 26, "will be lost forever.");
  const bool reset = loRaFishResetConfirmation.resetSelected();
  display.setCursor(3, 37);
  display.print(reset ? "  Cancel" : "> Cancel");
  display.setCursor(3, 46);
  display.print(reset ? "> Yes, reset pet" : "  Yes, reset pet");
  display.setColor(UIColor::secondary_txt);
  drawLoRaFishMenuHint(display);
}

static void startLoRaFishGuessGame() {
  const uint32_t seed=(uint32_t)micros() ^ (uint32_t)millis() ^
      (fish.ageMinutes<<16) ^ fish.rfEvents;
  randomSeed(seed);
  loRaFishGuessNumber=(uint8_t)random(1,10);
  loRaFishGuessPrevious=0;
  loRaFishGuessRounds=0;
  loRaFishGuessScore=0;
  loRaFishGuessHigher=true;
  loRaFishGuessResultShown=false;
  loRaFishGuessCorrect=false;
  loRaFishGuessComplete=false;
}

static void submitLoRaFishGuess() {
  tickLoRaFish();
  if (loRaFishGuessComplete) {
    startLoRaFishGuessGame();
    return;
  }

  uint8_t nextNumber=(uint8_t)random(1,10);
  while (nextNumber==loRaFishGuessNumber)
    nextNumber=(uint8_t)random(1,10);

  loRaFishGuessPrevious=loRaFishGuessNumber;
  loRaFishGuessCorrect=loRaFishGuessHigher
      ? nextNumber>loRaFishGuessNumber
      : nextNumber<loRaFishGuessNumber;
  loRaFishGuessNumber=nextNumber;
  loRaFishGuessRounds++;
  loRaFishGuessResultShown=true;

  if (loRaFishGuessCorrect) {
    loRaFishGuessScore++;
    if (fish.happiness<100) {
      fish.happiness++;
      saveLoRaFish();
    }
  }
  if (loRaFishGuessRounds>=5) loRaFishGuessComplete=true;
}

static void drawLoRaFishGuessGame(DisplayDriver& display) {
  const int w=display.width();
  drawLoRaFishHeader(display,"GUESS GAME","");
  display.setColor(UIColor::primary_txt);

  if (loRaFishGuessComplete) {
    char scoreLine[24];
    snprintf(scoreLine,sizeof(scoreLine),"SCORE %u / 5",(unsigned)loRaFishGuessScore);
    display.drawTextCentered(w/2,26,scoreLine);
    display.drawTextCentered(w/2,40,"HAPPY +1 PER WIN");
    display.setColor(UIColor::secondary_txt);
#if defined(LORAFISH_WATCH_TOUCH)
    display.drawTextCentered(w/2,55,"LONG HOLD:PLAY AGAIN");
#else
    display.drawTextCentered(w/2,55,"LONG: PLAY AGAIN");
#endif
    return;
  }

#if defined(LORAFISH_WATCH_TOUCH)
  // LilyGo T-Watch S3: lines moved up to make room for the tap hint.
  const int resultY=18, correctY=27, numberY=22, roundY=36;
#else
  const int resultY=21, correctY=31, numberY=25, roundY=42;
#endif
  char numberLine[20];
  if (loRaFishGuessResultShown) {
    snprintf(numberLine,sizeof(numberLine),"%u -> %u",
             (unsigned)loRaFishGuessPrevious,(unsigned)loRaFishGuessNumber);
    display.drawTextCentered(w/2,resultY,numberLine);
    display.drawTextCentered(w/2,correctY,loRaFishGuessCorrect?"CORRECT":"MISS");
  } else {
    snprintf(numberLine,sizeof(numberLine),"NUMBER %u",(unsigned)loRaFishGuessNumber);
    display.drawTextCentered(w/2,numberY,numberLine);
  }

  char roundLine[24];
  snprintf(roundLine,sizeof(roundLine),"ROUND %u/5  SCORE %u",
           (unsigned)(loRaFishGuessRounds+1),(unsigned)loRaFishGuessScore);
  display.drawTextCentered(w/2,roundY,roundLine);
  display.setColor(UIColor::secondary_txt);
#if defined(LORAFISH_WATCH_TOUCH)
  display.drawTextCentered(w/2,46,"TAP:SWAP VALUE");
  display.drawTextCentered(w/2,55,loRaFishGuessHigher?"HIGHER # HOLD:PICK":"LOWER # HOLD:PICK");
#else
  display.drawTextCentered(w/2,55,loRaFishGuessHigher?"HIGHER  LONG: PICK":"LOWER  LONG: PICK");
#endif
}

static void drawLoRaFishDisplayMenu(DisplayDriver& display) {
  static const char* monoLabels[] = {"Screen timeout", "Brightness", "Firmware theme", "Screen colour", "Game rendering", "Pet species"};
  static const char* colorLabels[] = {"Screen timeout", "Brightness", "Firmware theme", "Fish color", "Game rendering", "Pet species"};
  const uint8_t count = loRaFishDisplayOptionCount();
  drawLoRaFishHeader(display, "DISPLAY", "");
  display.setColor(UIColor::primary_txt);
  // Meck: rows 0 and 1 (screen timeout, brightness) are left out; the four
  // remaining rows fit without scrolling.
  uint8_t line = 0;
  for (uint8_t option = 0; option < count && line < 4; ++option) {
    if (loRaFishDisplayOptionHidden(option)) continue;
    display.setCursor(3, 18 + line*9);
    display.print(option == loRaFishDisplayOption ? "> " : "  ");
    display.print(loRaFishColorDisplay ? colorLabels[option] : monoLabels[option]);
    line++;
  }
  drawLoRaFishMenuHint(display);
}





static void drawLoRaFishPetSetup(DisplayDriver& display) {
  drawLoRaFishHeader(display,LORAGOTCHI_AIR_EDITION ? "CHOOSE AIR PET" : "CHOOSE WATER PET","");
  const char* rows[]={LoRaFishSpecies::label(loRaFishSpecies),"Mystery colours",
      loRaFishColorDisplay ? "Choose colours" : "Keep colours","Start pet"};
  display.setColor(UIColor::primary_txt);
  for (uint8_t i=0;i<4;++i) { display.setCursor(3,18+i*9);
    display.print(i==loRaFishPetSetupField ? "> " : "  "); display.print(rows[i]); }
  drawLoRaFishMenuHint(display);
}
static void drawLoRaFishColorMenu(DisplayDriver& display) {
  static const char* parts[] = {"Accent", "Body", "Eyes", "Start fish"};
  const uint8_t colors[] = {loRaFishScaleColor, loRaFishColor, loRaFishEyeColor};
  drawLoRaFishHeader(display, loRaFishNeedsPetSetup ? "PET COLOURS" : (loRaFishNeedsAppearanceSetup ? "NEW FISH" : "FISH COLOR"), "");
  display.setColor(UIColor::primary_txt);
  for (uint8_t row = 0; row < ((loRaFishNeedsAppearanceSetup || loRaFishNeedsPetSetup) ? 4 : 3); ++row) {
    display.setCursor(3, 18 + row*9);
    display.print(row == loRaFishColorField ? "> " : "  ");
    display.print(row==3 && loRaFishNeedsPetSetup ? "Done colours" : parts[row]);
    if (row < 3) display.drawTextRightAlign(display.width()-3, 18 + row*9,
        colors[row] > 6 ? "Inherited" : loRaFishColorNames[colors[row]]);
  }
  drawLoRaFishMenuHint(display);
}

static void drawLoRaFishTimeMenu(DisplayDriver& display) {
  const int w=display.width();
  char value[20];
  drawLoRaFishHeader(display,"SCHEDULE","");

  const char* labels[]={"Sleep","Wake","UTC offset"};
  const int hours[]={loRaFishSleepHour,loRaFishWakeHour};
  display.setColor(UIColor::primary_txt);
  for (uint8_t row=0; row<LORAFISH_TIME_FIELDS; row++) {   // Meck: no UTC offset row
    if (row<2) snprintf(value,sizeof(value),"%02d:00",hours[row]);
    else loRaFishFormatUtcOffset(value,sizeof(value),false);
    display.setCursor(3,22+row*11);
    display.print(row==loRaFishTimeField ? ">" : " ");
    display.print(row==2 ? "Offset" : labels[row]);
    display.drawTextRightAlign(w-3,22+row*11,value);
  }
  display.setColor(UIColor::secondary_txt);
  drawLoRaFishMenuHint(display);
}

static void drawLoRaFishTimeoutMenu(DisplayDriver& display) {
  const int w=display.width();
  drawLoRaFishHeader(display,"TIMEOUT","");

  display.setColor(UIColor::primary_txt);
  for (uint8_t row=0; row<3; row++) {
    const uint8_t setting=row==0 ? loRaFishTimeoutAwakeSetting
                                 : row==1 ? loRaFishTimeoutAsleepSetting : loRaFishAlwaysOnDimSetting;
    const char* label=row==0 ? "Awake" : row==1 ? "Asleep" : "Dim after";
    const char* value=row<2 ? loRaFishTimeoutShortNames[min((uint8_t)5,setting)]
                : loRaFishAlwaysOnDimNames[min((uint8_t)2,loRaFishAlwaysOnDimSetting)];
    display.setCursor(3,22+row*12);
    display.print(row==loRaFishTimeoutField ? "> " : "  ");
    display.print(label);
    display.drawTextRightAlign(w-3,22+row*12,value);
  }
  display.setColor(UIColor::secondary_txt);
  drawLoRaFishMenuHint(display);
}



#ifdef PIN_BUZZER
static void drawLoRaFishSoundMenu(DisplayDriver& display) {
  const int w=display.width();
  static const char* labels[]={"Volume","Wake alarm","Sleep cue","Msg tone"};
  const char* values[]={
    loRaFishVolumeNames[min((uint8_t)4,loRaFishBuzzerVolume)],
    loRaFishWakeSoundNames[min((uint8_t)3,loRaFishWakeSound)],
    loRaFishSleepSoundNames[min((uint8_t)2,loRaFishSleepSound)],
    loRaFishMessageSoundNames[min((uint8_t)3,loRaFishMessageSound)],
  };
  drawLoRaFishHeader(display,"SOUND","");
  display.setColor(UIColor::primary_txt);
  for (uint8_t row=0; row<4; row++) {
    display.setCursor(3,18+row*9);
    display.print(row==loRaFishSoundField ? "> " : "  ");
    display.print(labels[row]);
    display.drawTextRightAlign(w-3,18+row*9,values[row]);
  }
  display.setColor(UIColor::secondary_txt);
  drawLoRaFishMenuHint(display);
}
#endif

static uint32_t loRaFishDXContactIndex=0;
// Selection is a persistent-contact index, never a filtered row number.
static uint8_t loRaFishDXDestinationKey[PUB_KEY_SIZE];
static bool loRaFishDXDestinationKnown = false;

static bool loRaFishDXDestination(ContactInfo& c) {
  if (loRaFishDXDestinationKnown) {
    const ContactInfo* found = the_mesh.lookupContactByPubKey(loRaFishDXDestinationKey, PUB_KEY_SIZE);
    if (!found) return false;
    c = *found;
    return true;
  }
  return the_mesh.getContactByIdx(loragotchiDXHome.destinationIndex, c);   // Meck: no anonymous-slot offset
}

static bool loRaFishDXEligible(const ContactInfo& c) {
  // A tank remains an honest MeshCore repeater advert, not a companion that
  // silently forwards. Only explicitly marked tanks join the visit picker.
  // Names are discovery hints, not authentication; the transaction still binds
  // to the selected full public key and requires the normal LFG1 handshake.
  const bool tank = c.type == ADV_TYPE_REPEATER &&
      !strncmp(c.name, "LRX1 ", 5);
  return (c.type == ADV_TYPE_CHAT || tank) && LoRaFishText::hasFish(c.name, sizeof(c.name));
}

static uint32_t loRaFishDXContactCount(uint32_t* selectedRow = nullptr) {
  uint32_t count = 0;
  for (int i = 0; i < the_mesh.getNumContacts(); ++i) {
    ContactInfo c;
    if (the_mesh.getContactByIdx((uint32_t)i, c) && loRaFishDXEligible(c)) {   // Meck: no anonymous-slot offset
      if (selectedRow && (uint32_t)i == loRaFishDXContactIndex) *selectedRow = count;
      ++count;
    }
  }
  return count;
}

static bool loRaFishDXGetContact(ContactInfo& c) {
  const int available = the_mesh.getNumContacts();
  if (available <= 0) return false;
  const uint32_t count = (uint32_t)available;
  if (loRaFishDXContactIndex >= count) loRaFishDXContactIndex = 0;
  for (uint32_t offset = 0; offset < count; ++offset) {
    const uint32_t index = (loRaFishDXContactIndex + offset) % count;
    if (the_mesh.getContactByIdx(index, c) && loRaFishDXEligible(c)) {   // Meck: no anonymous-slot offset
      loRaFishDXContactIndex = index;
      return true;
    }
  }
  return false;
}

static void moveLoRaFishDXContact(bool previous) {
  const int available = the_mesh.getNumContacts();
  if (available <= 0) return;
  const uint32_t count = (uint32_t)available;
  loRaFishDXContactIndex %= count;
  for (uint32_t step = 1; step <= count; ++step) {
    const uint32_t index = (loRaFishDXContactIndex + (previous ? count - step : step)) % count;
    ContactInfo c;
    if (the_mesh.getContactByIdx(index, c) && loRaFishDXEligible(c)) {   // Meck: no anonymous-slot offset
      loRaFishDXContactIndex = index;
      return;
    }
  }
}

static void drawLoRaFishName(DisplayDriver& display, int y, const char* name, size_t capacity) {
  char text[32];
  const size_t columns = min((int)sizeof(text) - 1, max(0, (display.width() - 6) / 6));
  LoRaFishText::display(text, columns + 1, name, capacity);
  display.drawTextCentered(display.width() / 2, y, text);
}

static void drawLoRaFishDX(DisplayDriver& display) {
  const int w=display.width(),h=display.height();
  const bool choosingContact = loRaFishPage == LORAFISH_DX_CONTACT_PAGE;
  char tb[8],db[24]; loRaFishClock(tb,sizeof(tb),db,sizeof(db));
  drawLoRaFishHeader(display,"DX VISIT",tb);
  display.setColor(UIColor::primary_txt);
  const char* returnStatus=loragotchiDXGuestReturn.status==LoRaFishGuestReturn::Pending?"RETURNING VISITOR":
      loragotchiDXGuestReturn.status==LoRaFishGuestReturn::Failed?"RETURN UNCONFIRMED":
      loragotchiDXGuestReturn.status==LoRaFishGuestReturn::Confirmed?"RETURN DELIVERED":"Visit a friend";
  if (!choosingContact && loragotchiDXGuestReturn.status != LoRaFishGuestReturn::Idle &&
      (loragotchiDXHome.away || loragotchiDXHome.pending || loragotchiDXHome.committing))
    display.drawTextCentered(w/2,16,returnStatus);

  if(loragotchiDXHome.away) {
    display.drawTextCentered(w/2,27,loragotchiDXVisit.phase == LoRaFishVisit::Unconfirmed ?
        "RETURN UNCONFIRMED" : loragotchiDXVisit.phase == LoRaFishVisit::Recall ? "RECALLING..." : (loragotchiDXAirFallback ? "FISH FALLBACK" : "FISH AWAY"));
    display.setColor(UIColor::secondary_txt);
    drawLoRaFishName(display,39,loragotchiDXHome.destinationName,sizeof(loragotchiDXHome.destinationName));
  } else if(loragotchiDXHome.committing) {
    display.drawTextCentered(w/2,28,loragotchiDXVisit.phase == LoRaFishVisit::Unconfirmed ?
        "UNCONFIRMED" : loragotchiDXVisit.phase == LoRaFishVisit::Recall ? "RECALLING..." : (loragotchiDXAirFallback ? "DELIVERING FISH" : "DELIVERING..."));
    display.setColor(UIColor::secondary_txt);
    drawLoRaFishName(display,40,loragotchiDXHome.destinationName,sizeof(loragotchiDXHome.destinationName));
  } else if(loragotchiDXHome.pending) {
    display.drawTextCentered(w/2,28,"CALLING...");
    display.setColor(UIColor::secondary_txt);
    drawLoRaFishName(display,40,loragotchiDXHome.destinationName,sizeof(loragotchiDXHome.destinationName));
  } else if (!choosingContact) {
    display.drawTextCentered(w/2,27,loragotchiDXVisit.phase == LoRaFishVisit::NoReply ? "NO REPLY - RETRY" : returnStatus);
    display.setColor(UIColor::secondary_txt);
#if !defined(LORAFISH_WATCH_TOUCH)   // LilyGo T-Watch S3: the hold hint is at the bottom
#if defined(WIO_TRACKER_L1)
    display.drawTextCentered(w/2,39,"Center to choose");
#else
    display.drawTextCentered(w/2,39,"Hold to choose");
#endif
#endif
  } else {
    ContactInfo c;
    if(loRaFishDXGetContact(c)) {
      drawLoRaFishName(display,27,c.name,sizeof(c.name));
      uint32_t row = 0;
      const uint32_t count = loRaFishDXContactCount(&row);
      char b[28]; snprintf(b,sizeof(b),"%lu/%lu fish tanks",
          (unsigned long)(row+1),(unsigned long)count);
      display.setColor(UIColor::secondary_txt);
      display.drawTextCentered(w/2,39,b);
    } else {
      display.drawTextCentered(w/2,27,"NO FISH TANKS");
      display.setColor(UIColor::secondary_txt);
      display.drawTextCentered(w/2,39,LORAGOTCHI_AIR_EDITION ? "Animal-marked peers" : "Water-marked friends");
    }
  }
  display.setColor(UIColor::secondary_txt);
#if defined(LORAFISH_WATCH_TOUCH)
  // LilyGo T-Watch S3: the footer already shows the taps; only hold needs a hint.
  const char* hint = "LONG HOLD:OPEN";
  if (choosingContact) {
    if (loragotchiDXHome.away || loragotchiDXHome.committing) hint = "LONG HOLD:RECALL";
    else if (loragotchiDXHome.pending) hint = "";   // nothing to hold for while waiting
    else hint = "LONG HOLD:SEND";
  }
#elif defined(WIO_TRACKER_L1)
  const char* hint = "CENTER:OPEN MENU:BACK";
  if (choosingContact) {
    if (loragotchiDXHome.away || loragotchiDXHome.committing) hint = "CENTER:RECALL M:BACK";
    else if (loragotchiDXHome.pending) hint = "MENU:BACK";
    else hint = "CENTER:SEND MENU:BACK";
  }
#else
  const char* hint = "1:NEXT 2:BACK L:OPEN";
  if (choosingContact) {
    if (loragotchiDXHome.away || loragotchiDXHome.committing) hint = "2:BACK L:RECALL";
    else if (loragotchiDXHome.pending) hint = "2:BACK";
    else hint = "1:NEXT 2:BACK L:SEND";
  }
#endif
  display.drawTextCentered(w/2,h-9,hint);
}

static void drawLoRaFishRFMonitor(DisplayDriver& display, UITask* task) {
  const int w=display.width(), h=display.height();

  // Capture one history point per actual MeshCore RX sample.
  if (lorafish_rf_sample_seq != loRaFishRfSeenSeq) {
    loRaFishRfSeenSeq = lorafish_rf_sample_seq;
    int v=(int)lorafish_last_rssi;
    if (v < -127) v=-127;
    if (v > -20) v=-20;
    if (loRaFishRfHistoryCount < 48) {
      loRaFishRfHistory[loRaFishRfHistoryCount++]=(int8_t)v;
    } else {
      memmove(&loRaFishRfHistory[0],&loRaFishRfHistory[1],47);
      loRaFishRfHistory[47]=(int8_t)v;
    }
  }

  char right[16];
  uint16_t mv=loRaFishDisplayBattery(task);
  int batt=(int)((mv-3300L)*100L/(4200L-3300L));
  batt=constrain(batt,0,100);
  snprintf(right,sizeof(right),"BAT %d%%",batt);
  drawLoRaFishHeader(display,"RF MONITOR",right);

  display.setColor(UIColor::primary_txt);
  char line[32];
  snprintf(line,sizeof(line),"RSSI %.0f  SNR %.1f",lorafish_last_rssi,lorafish_last_snr);
  display.setCursor(3,20);
  display.print(line);

  // 48-column RSSI history graph. -120 dBm is bottom, -40 dBm is top.
  const int gx=3, gy=31, gw=min(48,w-6), gh=20;
  display.setColor(UIColor::secondary_txt);
  display.fillRect(gx,gy+gh,gw,1);
  display.fillRect(gx,gy,1,gh+1);
  int start=max(0,(int)loRaFishRfHistoryCount-gw);
  for(int i=start;i<(int)loRaFishRfHistoryCount;i++) {
    int r=loRaFishRfHistory[i];
    int level=constrain((r+120)*gh/80,0,gh);
    int x=gx+(i-start);
    display.fillRect(x,gy+gh-level,1,max(1,level));
  }

  display.setColor(UIColor::secondary_txt);
  if (lorafish_last_rf_ms==0) {
    display.drawTextRightAlign(w-2,55,"RX --");
  } else {
    unsigned long age=(millis()-lorafish_last_rf_ms)/1000UL;
    snprintf(line,sizeof(line),"RX %lus",age);
    display.drawTextRightAlign(w-2,55,line);
  }

  // Graphical battery gauge.
  int bx=3, by=55, bw=38, bh=7;
  display.drawRect(bx,by,bw,bh);
  display.fillRect(bx+bw,by+2,2,3);
  int fill=(batt*(bw-4))/100;
  if(fill>0) display.fillRect(bx+2,by+2,fill,bh-4);
}

// ---- Range Check (LoRagotchi-DX v1.2.0, colour screens) -------------------------
// Sends the stock zero-hop "node discover" probe (repeaters only, short replies)
// and grades the replies that come back. See LoRaFishRangeCheck.h.
static LoRaFishRangeCheck::Session loRaFishRange;

static bool sendLoRaFishRangeProbe() {
  uint8_t cmd[6];
  cmd[0] = 0x80 | 1;    // CTL_TYPE_NODE_DISCOVER_REQ, prefix-only replies keep them short
  cmd[1] = (1 << 2);    // ADV_TYPE_REPEATER only: fewest replies, least airtime
  uint32_t tag = 0;
  the_mesh.getRNG()->random((uint8_t*)&tag, 4);
  if (!tag) tag = 1;
  memcpy(&cmd[2], &tag, 4);
  mesh::Packet* req = the_mesh.createControlData(cmd, sizeof(cmd));
  if (!req) return false;
  the_mesh.sendZeroHop(req);
  loRaFishRange.start(millis(), tag);
  return true;
}

// Opens the Range Check page (from Options) or checks again (on the page).
// 1 probe sent, 2 too soon (waitSeconds says how long), 3 the radio could not queue it.
static uint8_t selectLoRaFishRange(uint32_t now, uint32_t& waitSeconds) {
  loRaFishPage = LORAFISH_RANGE_PAGE;
  if (!loRaFishRange.canStart(now)) { waitSeconds = loRaFishRange.waitSeconds(now); return 2; }
  return sendLoRaFishRangeProbe() ? 1 : 3;
}

static void drawLoRaFishRangeCheck(DisplayDriver& display, UITask* task) {
  (void)task;
  const int w=display.width(), h=display.height();
  drawLoRaFishHeader(display,"RANGE CHECK","");
  const uint32_t now=millis();
  const auto state=loRaFishRange.state(now);
  char line[40];
  display.setColor(UIColor::primary_txt);
  display.setTextSize(2);
  if (state==LoRaFishRangeCheck::State::Idle) {
    display.drawTextCentered(w/2,24,"READY");
  } else if (state==LoRaFishRangeCheck::State::Listening) {
    display.drawTextCentered(w/2,24,"CHECKING");
  } else {
    const auto v=loRaFishRange.verdict();
    if (v==LoRaFishRangeCheck::Verdict::None || v==LoRaFishRangeCheck::Verdict::Weak)
      display.setColor(UIColor::warning_txt);
    display.drawTextCentered(w/2,24,LoRaFishRangeCheck::word(v));
  }
  display.setTextSize(1);
  display.setColor(UIColor::secondary_txt);
  if (state==LoRaFishRangeCheck::State::Idle) {
    display.drawTextCentered(w/2,42,"Asks nearby repeaters");
  } else if (state==LoRaFishRangeCheck::State::Listening) {
    snprintf(line,sizeof(line),"Listening %lus  heard %u",(unsigned long)loRaFishRange.secondsLeft(now),
             (unsigned)loRaFishRange.replies());
    display.drawTextCentered(w/2,42,line);
  } else if (loRaFishRange.replies()==0) {
    display.drawTextCentered(w/2,42,"No repeater answered");
    display.drawTextCentered(w/2,51,"Try higher up or outside");
  } else {
    snprintf(line,sizeof(line),"%u repeater%s answered",(unsigned)loRaFishRange.replies(),
             loRaFishRange.replies()==1?"":"s");
    display.drawTextCentered(w/2,42,line);
    snprintf(line,sizeof(line),"Best RSSI %d  SNR %.1f",loRaFishRange.bestRssiDbm(),
             loRaFishRange.bestSnrQuarterDb()/4.0f);
    display.drawTextCentered(w/2,51,line);
  }
  display.drawTextCentered(w/2,h-9,"HOLD:CHECK AGAIN  ESC:BACK");   // Meck-P4 keys
}

static void drawLoRaFishGNSS(DisplayDriver& display, UITask* task) {
  // Meck-P4: no GNSS page (LORAFISH_NO_GNSS_PAGE); kept so the page switch compiles.
  (void)task;
  drawLoRaFishHeader(display,"GNSS","OFF");
  display.setColor(UIColor::primary_txt);
  display.drawTextCentered(display.width()/2,27,"NO RECEIVER");
}


// T-Deck 16-bit aquarium scenery. All shapes are integer pixel primitives;
// no spritesheets, dynamic allocation, or additional flash partitions.
#if defined(LORAFISH_TDECK_PIXEL_ART)
static void drawTDeckPixelAquarium(DisplayDriver& d) {
  const int w=d.width(), h=d.height();
  const int top=17, bottom=h-17, span=bottom-top;
  if (span<30) return;
  // Four broad bands reduce large SPI transactions on the unbuffered LCD.
  static const uint16_t water[4]={0x0129,0x016B,0x01AD,0x01EF};
  for(int i=0;i<4;i++) {
    const int y0=top+span*i/4, y1=top+span*(i+1)/4;
    d.setColor(water[i]); d.fillRect(0,y0,w,y1-y0);
  }
  // Broken pixel-light shafts near the surface.
  d.setColor(0x2B95);
  for(int i=0;i<5;i++) {
    const int x=19+i*(w-38)/4;
    for(int j=0;j<5;j++) d.fillRect(x-j*2,top+3+j*5,3,3);
  }
  // Distant reef: stepped silhouettes behind the swimming fish.
  d.setColor(0x0168);
  for(int i=0;i<9;i++) {
    const int x=i*41-12, y=bottom-25-(i%3)*5;
    d.fillRect(x,y,29,bottom-y);
    d.fillRect(x+7,y-5,15,6);
    d.fillRect(x+11,y-9,7,5);
  }
  // Layered sandy floor and chunky rocks.
  d.setColor(0x5AC9); d.fillRect(0,bottom-13,w,13);
  d.setColor(0x9C6B); d.fillRect(0,bottom-9,w,9);
  d.setColor(0xDDAF); d.fillRect(0,bottom-9,w,2);
  for(int i=0;i<7;i++) {
    const int x=12+i*49;
    d.setColor((i&1)?0x39A8:0x3187);
    d.fillRect(x,bottom-18,21,7);
    d.fillRect(x+4,bottom-22,13,5);
    d.setColor(0x6B6D); d.fillRect(x+5,bottom-21,5,2);
  }
  // Pixel seaweed: three offset stems, subtly animated.
  for(int i=0;i<9;i++) {
    const int x=9+i*38, base=bottom-10;
    const int sway=(int)((millis()/420UL+i*3)%5)-2;
    d.setColor((i&1)?0x04E7:0x05A8);
    for(int j=0;j<5;j++) {
      const int yy=base-j*6;
      const int xx=x+((j&1)?sway:-sway);
      d.fillRect(xx,yy,3,7);
      if(j>0 && j<4) d.fillRect(xx+((j&1)?3:-4),yy+1,5,2);
    }
  }
  // Sparse animated floating pixels, distinct from existing bubbles.
  d.setColor(0x65DB);
  for(int i=0;i<13;i++) {
    const int x=7+(i*53)%(w-14);
    const int y=top+5+(int)((i*29+millis()/280UL)%(unsigned)(span-24));
    d.fillRect(x,y,2,2);
  }
}
#endif

static void drawLoRaFishBubbles(DisplayDriver& display) {
  const int h = display.height();

  // Different speeds and starting positions so they don't move together.
  int y1 = h - 10 - ((millis() / 180) % 35);
  int y2 = h - 10 - ((millis() / 260 + 13) % 38);
  int y3 = h - 10 - ((millis() / 340 + 25) % 36);

  // Gentle sideways wobble.
  int x1 = 15 + (int)(2.0f * sinf(millis() / 700.0f));
  int x2 = 29 + (int)(2.0f * sinf(millis() / 900.0f));
  int x3 = display.width() - 18 +
           (int)(2.0f * sinf(millis() / 800.0f));

  display.setColor(UIColor::secondary_txt);

  display.drawBubble(x1, y1, 2);   // Meck-P4: round bubbles (the watch: squares)
  display.drawBubble(x2, y2, 3);
  display.drawBubble(x3, y3, 2);
}


static void drawLoRaFishPoop(DisplayDriver& display, int x, int y, uint8_t phase) {
  display.setColor(UIColor::primary_txt);
  int wobble = phase & 1;

  // v0.3.5.3: gloriously oversized 9x8 Tamagotchi-style pile.
  display.fillRect(x+4+wobble, y,   2,1);
  display.fillRect(x+3,        y+1, 4,1);
  display.fillRect(x+2,        y+2, 5,1);
  display.fillRect(x+1,        y+3, 7,2);
  display.fillRect(x,          y+5, 9,2);
  display.fillRect(x+1,        y+7, 7,1);

  // Three-phase animated stink trails.
  uint8_t stink = (millis()/280UL + phase) % 3;
  if (stink == 0) {
    display.fillRect(x+1,y-5,1,2);
    display.fillRect(x+2,y-7,1,2);
    display.fillRect(x+6,y-6,1,2);
    display.fillRect(x+7,y-8,1,2);
  } else if (stink == 1) {
    display.fillRect(x+2,y-5,1,2);
    display.fillRect(x+1,y-7,1,2);
    display.fillRect(x+7,y-6,1,2);
    display.fillRect(x+6,y-8,1,2);
  } else {
    display.fillRect(x+1,y-6,1,2);
    display.fillRect(x+2,y-8,1,2);
    display.fillRect(x+6,y-5,1,2);
    display.fillRect(x+7,y-7,1,2);
  }
}

static void drawLoRaFishHygiene(DisplayDriver& display) {
  const int w=display.width(), h=display.height();
  const int floorY=h-20;
  uint8_t wiggle=(millis()/350UL)&1;

  static const int poopX[3]={20,58,96};
  for(uint8_t i=0;i<loRaFishPoopCount && i<LORAFISH_MAX_POOP;i++)
    drawLoRaFishPoop(display,poopX[i],floorY-8,wiggle ^ (i&1));

  if (loRaFishCleaning) {
    float p=(millis()-loRaFishCleaningStarted)/(float)LORAFISH_CLEAN_MS;
    if(p>1.0f) p=1.0f;
    int bx=-8+(int)((w+10)*p);

    // Tiny broom: diagonal handle + 7px brush.
    display.setColor(UIColor::primary_txt);
    fishLine(display,bx+5,floorY-15,bx,floorY-5);
    display.fillRect(bx-3,floorY-5,8,2);
    display.fillRect(bx-2,floorY-3,1,2);
    display.fillRect(bx,floorY-3,1,2);
    display.fillRect(bx+2,floorY-3,1,2);
    display.fillRect(bx+4,floorY-3,1,2);

    // Poop already passed by the broom visually disappears.
    for(uint8_t i=0;i<loRaFishPoopCount && i<LORAFISH_MAX_POOP;i++) {
      if (poopX[i]+9 > bx+5)
        drawLoRaFishPoop(display,poopX[i],floorY-8,wiggle ^ (i&1));
    }
  }
}

#if LORAGOTCHI_AIR_EDITION
static void drawLoRaFishAirHabitat(DisplayDriver& display) {
  const int w=display.width(),h=display.height();
  // Native driver primitives, no offscreen buffer or underwater colour-board art.
  display.setColor(UIColor::secondary_txt);
  display.fillRect(8,20,10,1);display.fillRect(11,18,4,1);
  display.fillRect(w-24,23,14,1);display.fillRect(w-20,21,6,1);
  display.fillRect(2,h-15,w-4,1);
}
#endif

static void drawLoRaFishMeshSparkle(DisplayDriver& display,int x,int y);
static void drawLoRaFishAquarium(DisplayDriver& display, UITask* task) {
  const int w=display.width(), h=display.height();
  char tb[8], db[24];
  loRaFishClock(tb,sizeof(tb),db,sizeof(db));
#if LORAGOTCHI_AIR_EDITION
  drawLoRaFishAirHabitat(display);
#elif defined(LORAFISH_CARDPUTER_25D)
  drawCardputerTankDepth(LORAFISH_SCENERY_CANVAS(display));
#elif defined(LORAFISH_TDECK_PIXEL_ART)
  drawTDeckPixelAquarium(display);
#endif
  drawLoRaFishHeader(display,loRaFishDisplayName(),tb);
  drawLoRaFishTankBattery(display,task,tb);

  display.setColor(UIColor::secondary_txt);
  display.fillRect(2,h-15,w-4,1);
#if !LORAGOTCHI_AIR_EDITION && !defined(LORAFISH_P4_AQUARIUM)
  drawLoRaFishBubbles(display);   // Meck-P4: the Aquarium scenery draws its own bubbles
#endif
  //display.drawRect(15,21,2,2);
  //display.drawRect(24,31,3,3);
  //display.drawRect(w-18,20,2,2);
  //display.fillRect(6,h-16,2,6);
  //display.fillRect(w-9,h-18,2,8);

  int x=0, y=0;
  bool right=true;
  loRaFishNaturalPosition(w,x,y,right);
#if LORAGOTCHI_AIR_EDITION
  LoRaFishSpecies::habitatPosition(loRaFishSpecies,fish.evolution,w,(uint32_t)millis(),0,x,y,right);
#endif

  if (loRaFishFeeding) {
    const unsigned long elapsed=millis()-loRaFishFeedStarted;
    const int foodX=w/2+18;
    const int targetX=foodX-15;
    const int targetY=35;

    if (elapsed<LORAFISH_FEED_DROP_MS) {
      const float dropProgress=elapsed/(float)LORAFISH_FEED_DROP_MS;
      const int foodY=18+(int)(16*dropProgress);
      display.setColor(UIColor::primary_txt);
      display.fillRect(foodX,foodY,2,2);
    }

    if (elapsed>=LORAFISH_FEED_NOTICE_MS && elapsed<LORAFISH_FEED_DONE_MS) {
      if (!loRaFishFeedChasing) {
        loRaFishFeedStartX=x;
        loRaFishFeedStartY=y;
        loRaFishFeedLastX=x;
        loRaFishFeedLastXValid=true;
        loRaFishFeedChasing=true;
      }

      const bool facingFood=targetX>=loRaFishFeedStartX;
      if (elapsed<LORAFISH_FEED_NOTICE_MS+LORAFISH_FEED_RUSH_MS) {
        const float rushProgress=(elapsed-LORAFISH_FEED_NOTICE_MS)/
            (float)LORAFISH_FEED_RUSH_MS;
        x=loRaFishFeedStartX+(int)((targetX-loRaFishFeedStartX)*rushProgress);
        y=loRaFishFeedStartY+(int)((targetY-loRaFishFeedStartY)*rushProgress);
        right=facingFood;
      } else if (elapsed<LORAFISH_FEED_DROP_MS+LORAFISH_FEED_EAT_MS) {
        x=targetX;
        y=targetY;
        right=facingFood;
      } else {
        const float returnProgress=(elapsed-LORAFISH_FEED_DROP_MS-
            LORAFISH_FEED_EAT_MS)/(float)LORAFISH_FEED_RETURN_MS;
        x=targetX+(int)((x-targetX)*returnProgress);
        y=targetY+(int)((y-targetY)*returnProgress);
        if (returnProgress<0.5f) right=facingFood;
      }

      if (loRaFishFeedLastXValid) {
        if (x>loRaFishFeedLastX) right=true;
        else if (x<loRaFishFeedLastX) right=false;
        loRaFishFeedLastX=x;
      }
    }

    if (elapsed>=LORAFISH_FEED_DONE_MS) {
      loRaFishFeeding=false;
      loRaFishFeedChasing=false;
      loRaFishFeedLastXValid=false;
    }
  }

 drawLoRaFishHygiene(display);
  const bool localSleeping = loRaFishIsSleeping();
  const int homeTargetX=localSleeping ? (loragotchiDXGuest.present ? w/3 : w/2-5) : x;
  const int homeTargetY=localSleeping ? 38 : y;
  loRaFishBeginTravelAnimation(loRaFishHomeTravelAnimation,w,homeTargetX,homeTargetY);
  if (!loragotchiDXHome.away && !loragotchiDXHome.committing) {
    // A guest must not freeze the host fish.  The home fish keeps its normal
    // swim path; if it is bedtime, only the home fish sleeps.
    bool homeTraveling=false;
    if (loRaFishHomeTravelAnimation.active && loRaFishHomeTravelAnimation.entering)
      homeTraveling=loRaFishDrawTravelAnimation(display,loRaFishHomeTravelAnimation);
    if (!homeTraveling && !loRaFishHomeTravelAnimation.active && localSleeping) {
      const int sleepX = loragotchiDXGuest.present ? w/3 : w/2-5;
      const int sleepY = 38;
      drawHomeFishSprite(display,sleepX,sleepY,true);
      display.setColor(UIColor::primary_txt);
      display.setCursor(min(w-4,sleepX+12), max(17,sleepY-11)); display.print("z");
      display.setCursor(min(w-4,sleepX+19), max(12,sleepY-16)); display.print("Z");
    } else if (!homeTraveling && !loRaFishHomeTravelAnimation.active) {
      drawHomeFishSprite(display,x,y,right);
      if (fish.ageMinutes>=LORAFISH_EGG_MINUTES && fish.ageMinutes<LORAFISH_LIFESPAN_MINUTES)
        drawLoRaFishMeshSparkle(display,x,y);   // awake, living pet only
#if defined(LORAFISH_FISH_WANDER) && defined(LORAFISH_TALL_TANK)
      if (!loRaFishFeeding) {
        int wx, wy; bool wright; LoRaFishWanderInfo info;
        loRaFishWanderPosition(w, fish.evolution, 0, wx, wy, wright, &info);
        drawLoRaFishWanderBubbles(display, x, y, right, fish.evolution, info);
      }
#endif
    }
  } else {
    const bool homeLeaving=loRaFishHomeTravelAnimation.active &&
        !loRaFishHomeTravelAnimation.entering &&
        loRaFishDrawTravelAnimation(display,loRaFishHomeTravelAnimation);
    if (!homeLeaving && !loRaFishGuestTravelAnimation.active && !loragotchiDXGuest.present) {
      display.setColor(UIColor::secondary_txt);
      display.drawTextCentered(w/2,35,loragotchiDXHome.committing ?
          (loragotchiDXVisit.phase == LoRaFishVisit::Unconfirmed ? "VISIT UNCONFIRMED" : "DELIVERING...") : "FISH DX AWAY");
    }
  }

  const bool guestPresent=loragotchiDXGuest.present;
  const uint8_t guestStage=guestPresent ? loragotchiDXGuest.stage : loRaFishGuestTravelAnimation.stage;
  unsigned long guestPeriod=8000UL;
  if(guestStage==0) guestPeriod=5200UL;
  else if(guestStage==1) guestPeriod=6500UL;
  else if(guestStage>=3) guestPeriod=11000UL;
  int gx=0,gy=0; bool gright=true;
  loRaFishNaturalPositionForStage(w,guestStage,guestPeriod/2,gx,gy,gright);
#if LORAGOTCHI_AIR_EDITION
  LoRaFishSpecies::habitatPosition(guestPresent ? loragotchiDXGuest.species :
      loRaFishGuestTravelAnimation.species,guestStage,w,(uint32_t)millis(),2700,gx,gy,gright);
#endif
  loRaFishBeginTravelAnimation(loRaFishGuestTravelAnimation,w,gx,gy);
  if (guestPresent) {
    // Same movement model as a lone fish, phase shifted by half a cycle.
    // This keeps the visitor inside the tank and removes the old erratic
    // full-screen sweep.
    const bool guestEntering=loRaFishGuestTravelAnimation.active &&
        loRaFishGuestTravelAnimation.entering &&
        loRaFishDrawTravelAnimation(display,loRaFishGuestTravelAnimation);
    if (!guestEntering && !loRaFishGuestTravelAnimation.active)
      drawFishSpriteForStage(display,gx,gy,gright,loragotchiDXGuest.stage,loRaFishGuestRenderAppearance(),loragotchiDXGuest.species);
    if (!loRaFishGuestTravelAnimation.active) {
      display.setColor(UIColor::secondary_txt);
      drawLoRaFishName(display,27,loragotchiDXGuest.guestName,sizeof(loragotchiDXGuest.guestName));
    }
  } else if (loRaFishGuestTravelAnimation.active && !loRaFishGuestTravelAnimation.entering) {
    loRaFishDrawTravelAnimation(display,loRaFishGuestTravelAnimation);
  }

  if (millis() < loRaFishEvolutionFlashUntil) {
    display.setColor(UIColor::secondary_txt);
    display.drawTextCentered(w/2,19,"* EVOLVED! *");
  } else if (fishReaction==1) display.drawTextCentered(w/2,19,"* MESSAGE *");
  else if (fishReaction==2) display.drawTextCentered(w/2,19,"* SENT *");
  else if (fishReaction==3) display.drawTextCentered(w/2,19,"* HELLO! *");

  const char* tankStage=fish.ageMinutes<LORAFISH_EGG_MINUTES ? "0" : fishStageName();
  drawLoRaFishTankStatusBar(display,tankStage,task);
}

static void drawLoRaFishStats(DisplayDriver& display, UITask* task) {
  const int w=display.width();
  char generation[12];
  snprintf(generation,sizeof(generation),"G%u",(unsigned)loRaFishGeneration);
  drawLoRaFishHeader(display,"STATS","");
  display.setColor(UIColor::primary_txt);
  char statLine[48];

  snprintf(statLine,sizeof(statLine),"Age  %luh %02lum",
           (unsigned long)(fish.ageMinutes/60UL),
           (unsigned long)(fish.ageMinutes%60UL));
  display.setCursor(2,21);
  display.print(statLine);
  display.drawTextRightAlign(w-2,21,generation);

  snprintf(statLine,sizeof(statLine),"Happy %u%%",(unsigned)fish.happiness);
  display.setCursor(2,31);
  display.print(statLine);

  snprintf(statLine,sizeof(statLine),"RF %lu  Msg %lu",
           (unsigned long)fish.rfEvents,
           (unsigned long)fish.messages);
  display.setCursor(2,41);
  display.print(statLine);

  snprintf(statLine,sizeof(statLine),"ACK %lu  BLE %s",
           (unsigned long)fish.txAcks,
           task->hasConnection()?"ON":"OFF");
  display.setCursor(2,51);
  display.print(statLine);
  display.setColor(UIColor::secondary_txt);
  display.fillRect(2,60,w-4,1);
}

static void drawLoRaFishClockPage(DisplayDriver& display, UITask* task) {
  const int w=display.width();
  char tb[8], db[24];
  bool meshTime = loRaFishClock(tb,sizeof(tb),db,sizeof(db));
  drawLoRaFishHeader(display,"CLOCK",task->hasConnection()?"PHONE":"MESH");

  display.setColor(UIColor::primary_txt);
  display.setTextSize(2);
  display.drawTextCentered(w/2,26,tb);
  display.setTextSize(1);
  display.drawTextCentered(w/2,44,db);
  display.setColor(UIColor::secondary_txt);
  display.drawTextCentered(w/2,55,meshTime ? "RTC + LOCAL OFFSET" : "build-time fallback");
}

static void drawLoRaFishPairing(DisplayDriver& display) {
  const int w=display.width();
  drawLoRaFishHeader(display,"PHONE PAIRING","BLE");

  uint32_t activePin = the_mesh.getBLEPin();

  display.setColor(UIColor::primary_txt);
  display.drawTextCentered(w/2,20,"MeshCore Companion");

  char pin[16];
  if (activePin != 0) {
    snprintf(pin,sizeof(pin),"%06lu",(unsigned long)activePin);
    display.setTextSize(2);
    display.drawTextCentered(w/2,30,pin);
    display.setTextSize(1);
    display.setColor(UIColor::secondary_txt);
    display.drawTextCentered(w/2,45,"PIN for phone");
#if !defined(LORAFISH_WATCH_TOUCH)   // LilyGo T-Watch S3: no Enter key on the touch screen
    display.drawTextCentered(w/2,55,"ENTER: next");
#endif
  } else {
    display.setColor(UIColor::secondary_txt);
    display.drawTextCentered(w/2,32,"No PIN configured");
    display.drawTextCentered(w/2,47,"BLE security off");
#if !defined(LORAFISH_WATCH_TOUCH)   // LilyGo T-Watch S3: no Enter key on the touch screen
    display.drawTextCentered(w/2,63,"ENTER: next");
#endif
  }
}

// Pet senses (LoRagotchi-DX v1.2.0): when the mesh suddenly gets much busier
// than it has been lately (LoRaFishMeshWeather.h: the newest minute is at least
// 2.5x the average of the minutes before it) the pet gets a brief sparkle, at
// most once every 3 minutes. RAM only; nothing is saved and nothing about the
// radio, food, growth, breeding or visits changes. Colour screen: three warm
// yellow twinkles round the pet for about 5 seconds.
static LoRaFishMeshWeather::Sense loRaFishMeshSense;

static void drawLoRaFishMeshSparkle(DisplayDriver& display,int x,int y) {
  if (!lorafish_rf_stats) return;                      // no packet heard yet
  const uint32_t now=(uint32_t)millis();
  loRaFishMeshSense.update(now,*lorafish_rf_stats);
  if (!loRaFishMeshSense.sparkling()) return;
  const int w=display.width(), h=display.height();
  const uint8_t frame=loRaFishMeshSense.frame(now);
  static const int8_t dx[3]={-17,15,19};
  static const int8_t dy[3]={-12,-15,3};
  for (uint8_t i=0;i<3;++i) {
    int cx=x+dx[i], cy=y+dy[i];
    cx=max(3,min(cx,w-4));                             // stay on screen, clear of header and floor
    cy=max(18,min(cy,h-18));
    display.drawGlint(cx,cy,((frame+i)&3)<2);          // glint: a star, then a dot
  }
}

static bool loRaFishIsSleeping() {
  return LoRaFishHappiness::sleeping((loRaFishLocalEpoch() / 3600) % 24,
                                    loRaFishSleepHour, loRaFishWakeHour);
}

static void drawLoRaFishSleeping(DisplayDriver& display, UITask* task) {
  const int w=display.width(), h=display.height();
  char tb[8], db[24];
  loRaFishClock(tb,sizeof(tb),db,sizeof(db));
#if LORAGOTCHI_AIR_EDITION
  drawLoRaFishAirHabitat(display);
#elif defined(LORAFISH_CARDPUTER_25D)
  drawCardputerTankDepth(LORAFISH_SCENERY_CANVAS(display));
  drawLoRaFishBubbles(display);
#elif defined(LORAFISH_TDECK_PIXEL_ART)
  // Sleeping fish stays inside the same aquarium as the awake fish.
  drawTDeckPixelAquarium(display);
  drawLoRaFishBubbles(display);
#endif
  drawLoRaFishHeader(display,loRaFishDisplayName(),tb);
  drawLoRaFishTankBattery(display,task,tb);

 drawHomeFishSprite(display,w/2-5,38,true);

display.setColor(UIColor::primary_txt);

display.setCursor(w/2+12, 27);
display.print("z");

display.setCursor(w/2+19, 22);
display.print("Z");

display.setCursor(w/2+27, 17);
display.print("Z");

display.setColor(UIColor::secondary_txt);
display.fillRect(2,h-15,w-4,1);
display.drawTextCentered(w/2,h-9,"Sleeping");
}

static void drawLoRaFishChannelNotice(DisplayDriver& display) {
  const int x = display.width() / 2;
  display.setTextSize(1);
  display.setColor(UIColor::primary_txt);
  display.drawTextCentered(x, 2, "#loragotchi-dx");
  display.drawTextCentered(x, 14, "Could not join");
  display.drawTextCentered(x, 26, "No free channel slot");
  display.drawTextCentered(x, 38, "Channels unchanged");
  display.setColor(UIColor::secondary_txt);
#if defined(LORAFISH_WATCH_TOUCH)
  display.drawTextCentered(x, 56, "TAP TO DISMISS");
#else
  display.drawTextCentered(x, 56, "CLICK TO DISMISS");
#endif
}

static void drawLoRaFishNameNotice(DisplayDriver& display) {
  const int x = display.width() / 2;
  drawLoRaFishHeader(display, "GET FOUND BY FRIENDS", "");
  display.setColor(UIColor::primary_txt);
  display.drawTextCentered(x, 18, LORAGOTCHI_SPECIES_EDITION ?
      (LORAGOTCHI_AIR_EDITION ? "Add an Air emoji to" : "Add a Water emoji to") : "Add a fish emoji to");
  display.drawTextCentered(x, 27, "your MeshCore name");
  display.drawTextCentered(x, 36, "to appear as a");
  display.drawTextCentered(x, 45, "LoRagotchi-DX tank.");
  display.setColor(UIColor::secondary_txt);
#if defined(LORAFISH_WATCH_TOUCH)
  display.drawTextCentered(x, 56, "TAP TO DISMISS");
#else
  display.drawTextCentered(x, 56, "CLICK TO DISMISS");
#endif
}

static void drawLoRaFishMonoDisplayNotice(DisplayDriver& display) {
  const int x = display.width() / 2;
  drawLoRaFishHeader(display, "MONO SCREEN COLOUR", "");
  display.setColor(UIColor::primary_txt);
  display.drawTextCentered(x, 18, "Choose your OLED panel");
  display.drawTextCentered(x, 28, "so colour peers can");
  display.drawTextCentered(x, 38, "render your visitor.");
  display.setColor(UIColor::secondary_txt);
  display.drawTextCentered(x, 56, "CLICK TO DISMISS");
}

static void drawLoRaFishAdoption(DisplayDriver& display) {
  drawLoRaFishHeader(display,"AQUARIUM EGGS","");
  display.setColor(UIColor::primary_txt);
  const bool saving=loRaFishEggApplying || loRaFishEggSession.phase==LoRaFishEgg::Offered;
  display.drawTextCentered(display.width()/2,17,saving ? "Saving egg..." :
      loRaFishEggSession.phase==LoRaFishEgg::Choose ? "Aquarium detected!" : "Looking for eggs...");
  display.drawTextEllipsized(3,29,display.width()-6,loRaFishEggTankName);
  display.drawTextCentered(display.width()/2,41,saving ? "Retrying if needed" :
      loRaFishEggSession.phase==LoRaFishEgg::Choose ? "Choose egg in app" : "Checking support");
#if defined(LORAFISH_WATCH_TOUCH)
  display.drawTextCentered(display.width()/2,55,saving ? "Please wait" : "Tap next/Hold skip");
#else
  display.drawTextCentered(display.width()/2,55,saving ? "Please wait" : "Click next/Hold skip");
#endif
}

static void drawLoRaFish(DisplayDriver& display, UITask* task) {
  if (loRaFishChannelNotice) {
    drawLoRaFishChannelNotice(display);
    return;
  }
  if (loRaFishNameNotice) {
    drawLoRaFishNameNotice(display);
    return;
  }
  if (loRaFishMonoDisplayNotice) {
    drawLoRaFishMonoDisplayNotice(display);
    return;
  }
  if (loRaFishAdoptionEligible) {
    drawLoRaFishAdoption(display);
    return;
  }
  if (loRaFishNeedsPetSetup && loRaFishPage!=9 && !loRaFishValuePicker.active()) loRaFishPage=LORAFISH_PET_SETUP_PAGE;
  if (loRaFishValuePicker.active()) {
    drawLoRaFishValuePicker(display);
    return;
  }
  if (millis() >= fishReactionUntil) fishReaction=0;

  const bool sleeping = loRaFishIsSleeping();

  switch (loRaFishPage) {
    case LORAFISH_PET_SETUP_PAGE: drawLoRaFishPetSetup(display); break;
    case 1: drawLoRaFishStats(display,task); break;
    case 2: drawLoRaFishClockPage(display,task); break;
    case 3: drawLoRaFishPairing(display); break;
    case 4: drawLoRaFishDX(display); break;
    case LORAFISH_DX_CONTACT_PAGE: drawLoRaFishDX(display); break;
    case 5: drawLoRaFishOptions(display,task); break;
    case 6: drawLoRaFishRFMonitor(display,task); break;
    case 7: drawLoRaFishGNSS(display,task); break;
    case LORAFISH_RANGE_PAGE: drawLoRaFishRangeCheck(display,task); break;
    case 8: drawLoRaFishDisplayMenu(display); break;
    case 9: drawLoRaFishColorMenu(display); break;
    case 10: drawLoRaFishTimeMenu(display); break;
    case 11: drawLoRaFishTimeoutMenu(display); break;
    case 12: drawLoRaFishDisplayMenu(display); break;
    case 13: drawLoRaFishDisplayMenu(display); break;
    case 15: drawLoRaFishDisplayMenu(display); break;
    case 16: drawLoRaFishGuessGame(display); break;
    case LORAFISH_RESET_CONFIRM_PAGE: drawLoRaFishResetConfirmation(display); break;
    case LORAFISH_ADVERT_PAGE: drawLoRaFishAdvertMenu(display); break;
  #ifdef PIN_BUZZER
    case 14: drawLoRaFishSoundMenu(display); break;
  #endif
    default:
      if (fish.ageMinutes >= LORAFISH_LIFESPAN_MINUTES) drawLoRaFishMemorial(display);
      else if (fish.ageMinutes < LORAFISH_EGG_MINUTES) drawLoRaFishEgg(display,task);
      // DX away state takes priority over the local sleep schedule.
      // drawLoRaFishAquarium() already handles away and guest states.
      else if (loragotchiDXHome.away || loragotchiDXGuest.present) drawLoRaFishAquarium(display,task);
      else if (sleeping) drawLoRaFishSleeping(display,task);
      else drawLoRaFishAquarium(display,task);
      break;
  }
}

#endif  // LORAFISH_UI: pet implementation

// ---- End of ported code ----

// =============================================================================
// Meck integration. Behaviour follows LoRagotchi-DX's UITask (HomeScreen's
// handleInput, handleLongPress, handleDoubleClick, handleWatchTouch and the
// pet part of UITask::loop), with these changes:
//   - the aquarium is a Meck home page; the menus are a screen opened from the
//     Games menu (main pages: Stats, DX visit, Options)
//   - pages Meck has its own version of are left out: clock, BLE PIN, RF
//     monitor, GNSS, guess game, screen timeout, brightness, sounds
//   - the fish never takes over the screen, brightness or screen timeout,
//     and makes no sounds
//   - start-up notices, egg adoption and the new pet setup are shown on the
//     fish screen; the aquarium page shows a prompt to open it
// =============================================================================

static UITask* s_task = nullptr;

static const uint8_t kMainPages[] = {1, 4, 5};   // Stats, DX visit, Options
static constexpr uint8_t kMainPageCount = sizeof(kMainPages);

static int mainPageIndex(uint8_t page) {
  for (uint8_t i = 0; i < kMainPageCount; i++) if (kMainPages[i] == page) return i;
  return -1;
}
static void stepMainPage(bool previous) {
  int i = mainPageIndex(loRaFishPage);
  if (i < 0) i = 0;
  i = (i + kMainPageCount + (previous ? -1 : 1)) % kMainPageCount;
  loRaFishPage = kMainPages[i];
}

static void alert(const char* text, int ms) {
  if (s_task) s_task->showAlert(text, ms);
}
static bool alertShowing() {
  return s_task != nullptr && s_task->isAlertShowing();
}

// Egg adoption and the new pet / colour setup need the fish screen.
static bool loRaFishTankNeedsMenu() {
  return loRaFishAdoptionEligible || loRaFishNeedsPetSetup || loRaFishNeedsAppearanceSetup;
}

// Display menu list, skipping the rows Meck leaves out.
static void stepDisplayOption(bool previous) {
  const uint8_t n = loRaFishDisplayOptionCount();
  for (uint8_t tries = 0; tries < n; tries++) {
    loRaFishDisplayOption = (uint8_t)((loRaFishDisplayOption + (previous ? n - 1 : 1)) % n);
    if (!loRaFishDisplayOptionHidden(loRaFishDisplayOption)) break;
  }
}

// ---- Watch touch steps (LoRagotchi-DX loRaFishWatch*Step) --------------------

// Value picker and the Guess game's Higher / Lower choice.
static bool watchValueStep(bool previous) {
  if (loRaFishValuePicker.active()) {
    loRaFishValuePicker.move(previous);
    return true;
  }
  if (loRaFishPage == 16) {
    if (!loRaFishGuessComplete) {
      loRaFishGuessHigher = !loRaFishGuessHigher;
      loRaFishGuessResultShown = false;
    }
    return true;
  }
  return false;
}

// Lists: Options, Display, DX contacts, Send advert, Reset confirmation.
static bool watchListStep(bool previous) {
  if (loRaFishPage == 5) {
    loRaFishWatchStepOption(previous);
    return true;
  }
  if (loRaFishPage == 12) {
    stepDisplayOption(previous);   // Meck: skips the rows left out
    return true;
  }
  if (loRaFishPage == LORAFISH_DX_CONTACT_PAGE) {
    if (!loragotchiDXHome.away && !loragotchiDXHome.pending && !loragotchiDXHome.committing)
      moveLoRaFishDXContact(previous);
    return true;
  }
  if (loRaFishPage == LORAFISH_ADVERT_PAGE) {
    if (previous) loRaFishAdvertMenu.previous();
    else loRaFishAdvertMenu.next();
    return true;
  }
  if (loRaFishPage == LORAFISH_RESET_CONFIRM_PAGE) {
    loRaFishResetConfirmation.toggle();
    return true;
  }
  return false;
}

// Setting screens with rows: hold on a row opens its value picker.
static bool watchFieldStep(bool previous) {
  if (loRaFishPage == LORAFISH_PET_SETUP_PAGE) {
    // Meck-P4: Up / Down (and swipes) move on Choose Water Pet too.
    loRaFishPetSetupField = (loRaFishPetSetupField + (previous ? 3 : 1)) % 4;
    return true;
  }
  if (loRaFishPage == 9) {
    const uint8_t n = loRaFishNeedsAppearanceSetup ? 4 : 3;
    loRaFishColorField = (loRaFishColorField + (previous ? n - 1 : 1)) % n;
    return true;
  }
  if (loRaFishPage == 10) {
    // Meck: Sleep and Wake rows only.
    loRaFishTimeField = (loRaFishTimeField + (previous ? LORAFISH_TIME_FIELDS - 1 : 1)) % LORAFISH_TIME_FIELDS;
    return true;
  }
  if (loRaFishPage == 11) {
    loRaFishTimeoutField = (loRaFishTimeoutField + (previous ? 2 : 1)) % 3;
    return true;
  }
  return false;
}

// Main pages: Meck's Stats, DX visit and Options.
static bool watchPageStep(bool previous) {
  if (mainPageIndex(loRaFishPage) < 0) return false;
  stepMainPage(previous);
  return true;
}

// ---- Click: LoRagotchi-DX HomeScreen::handleInput (short presses navigate) ----
static void click(bool previous) {
  if (dismissLoRaFishNotice()) return;   // the dismissal gesture must not also act
  if (loRaFishAdoptionEligible) {
    if (!loRaFishEggApplying && loRaFishEggSession.phase!=LoRaFishEgg::Offered)
      selectLoRaFishEggTank(true);
    return;
  }
  if (loRaFishValuePicker.active()) {
    loRaFishValuePicker.move(previous);
    return;
  }
  if (loRaFishPage == LORAFISH_ADVERT_PAGE) {
    if (previous) loRaFishAdvertMenu.previous();
    else loRaFishAdvertMenu.next();
    return;
  }
  if (loRaFishPage == LORAFISH_RESET_CONFIRM_PAGE) {
    loRaFishResetConfirmation.toggle();
    return;
  }
  auto move = [previous](uint8_t value, uint8_t count) -> uint8_t {
    return (value + (previous ? count - 1 : 1)) % count;
  };
  if (loRaFishPage == 5) {
    loRaFishWatchStepOption(previous);
  } else if (loRaFishPage == 12) {
    stepDisplayOption(previous);   // Meck: skips the rows left out
  } else if (loRaFishPage == LORAFISH_PET_SETUP_PAGE) {
    loRaFishPetSetupField = move(loRaFishPetSetupField,4);
  } else if (loRaFishPage == 9) {
    loRaFishColorField = move(loRaFishColorField, (loRaFishNeedsAppearanceSetup || loRaFishNeedsPetSetup) ? 4 : 3);
  } else if (loRaFishPage == 10) {
    loRaFishTimeField = move(loRaFishTimeField, LORAFISH_TIME_FIELDS);   // Meck: Sleep and Wake only
  } else if (loRaFishPage == 11) {
    loRaFishTimeoutField = move(loRaFishTimeoutField, 3);
  } else if (loRaFishPage == 16) {
    if (!loRaFishGuessComplete) {
      loRaFishGuessHigher = !loRaFishGuessHigher;
      loRaFishGuessResultShown = false;
    }
  } else if (loRaFishPage == LORAFISH_DX_CONTACT_PAGE) {
    if (!loragotchiDXHome.away && !loragotchiDXHome.pending && !loragotchiDXHome.committing) {
      moveLoRaFishDXContact(previous);
    }
  } else {
    stepMainPage(previous);   // Meck: main pages are Stats, DX visit, Options
  }
}

// Meck: flood adverts go through Meck's MyMesh (as the app's flood advert).
static bool loRaFishSendAdvert(bool flood) {
  return the_mesh.loRaFishAdvert(flood);
}

// ---- Hold: LoRagotchi-DX UITask::handleLongPress (Select) ---------------------
static int hold() {
  if (dismissLoRaFishNotice()) return LORAFISH_MENU_STAY;
  if (alertShowing()) return LORAFISH_MENU_STAY;
  if (loRaFishAdoptionEligible) { closeLoRaFishAdoption(); return LORAFISH_MENU_STAY; }
  if (loRaFishValuePicker.active()) {
    selectLoRaFishValue();
    return LORAFISH_MENU_STAY;
  }
  if (loRaFishPage == LORAFISH_ADVERT_PAGE) {
    const uint32_t now = millis();
    const auto result = loRaFishAdvertMenu.activate(now, true, loRaFishSendAdvert);
    if (result == AdvertMenu::Result::Sent) {
      closeLoRaFishAdvertMenu();
      fish.txAcks++;        // as LoRagotchi-DX's notify(ack), without Meck's buzz
      reactLoRaFish(2);
      alert("Advert queued!", 1000);
    } else if (result == AdvertMenu::Result::Back) {
      closeLoRaFishAdvertMenu();
    } else if (result == AdvertMenu::Result::RateLimited) {
      char message[24];
      snprintf(message, sizeof(message), "Wait %lus", (unsigned long)loRaFishAdvertMenu.waitSeconds(now));
      alert(message, 1000);
    } else if (result == AdvertMenu::Result::Failed) {
      alert("Advert failed", 1000);
    }
    return LORAFISH_MENU_STAY;
  }
  if (loRaFishPage == LORAFISH_RESET_CONFIRM_PAGE) {
    const bool reset = loRaFishResetConfirmation.confirm(true);
    cancelLoRaFishReset();
    if (reset) {
      resetLoRaFishPet();
      loRaFishPage = loRaFishNeedsPetSetup ? LORAFISH_PET_SETUP_PAGE :
          (loRaFishNeedsAppearanceSetup ? 9 : 0);
      loRaFishOption = LoRaFishOption::Advert;
      loRaFishHatchMelodyPlayed = false;
      if (!loRaFishNeedsAppearanceSetup) alert("New egg!", 900);
      // Meck: egg adoption and the pet setup run on this screen; otherwise
      // the new egg is shown on the aquarium page.
      if (!loRaFishTankNeedsMenu()) return LORAFISH_MENU_HOME;
    }
    return LORAFISH_MENU_STAY;
  }

  if (loRaFishPage == LORAFISH_RANGE_PAGE) {
    uint32_t waitSeconds = 0;
    const uint8_t r = selectLoRaFishRange(millis(), waitSeconds);
    if (r == 2) { char m[24]; snprintf(m, sizeof(m), "Wait %lus", (unsigned long)waitSeconds); alert(m, 1000); }
    else if (r == 3) alert("Check failed", 1000);
    return LORAFISH_MENU_STAY;
  }
  if (loRaFishPage == LORAFISH_PET_SETUP_PAGE) {
    if (loRaFishPetSetupField==0) openLoRaFishValue(LoRaFishSetting::Species);
    else if (loRaFishPetSetupField==1) chooseLoRaFishMysteryColours();
    else if (loRaFishPetSetupField==2 && loRaFishColorDisplay) { loRaFishPage=9; loRaFishColorField=0; }
    else if (loRaFishPetSetupField==3) {
      loRaFishNeedsPetSetup=loRaFishNeedsAppearanceSetup=false; loRaFishPage=0;
      loRaFishSyncDXAppearance(); saveLoRaFishSettings(); saveLoRaFish();
      return LORAFISH_MENU_HOME;   // Meck: the new pet on the aquarium page
    }
    return LORAFISH_MENU_STAY;
  }
  if (loRaFishPage == 9) {
    if (loRaFishColorField == 3 && (loRaFishNeedsAppearanceSetup || loRaFishNeedsPetSetup)) {
      loRaFishNeedsAppearanceSetup = false;
      loRaFishPage = loRaFishNeedsPetSetup ? LORAFISH_PET_SETUP_PAGE : 0;
      loRaFishSyncDXAppearance();
      saveLoRaFishSettings();
      saveLoRaFish();
      alert(loRaFishNeedsPetSetup ? "Colours ready!" : "Fish ready!", 700);
      if (loRaFishPage == 0) return LORAFISH_MENU_HOME;   // Meck: to the aquarium
    } else {
      const LoRaFishSetting fields[] = {LoRaFishSetting::Scales, LoRaFishSetting::Body, LoRaFishSetting::Eyes};
      openLoRaFishValue(fields[loRaFishColorField % 3]);
    }
    return LORAFISH_MENU_STAY;
  }
  if (loRaFishPage == 10) {
    const LoRaFishSetting fields[] = {LoRaFishSetting::SleepHour, LoRaFishSetting::WakeHour, LoRaFishSetting::UtcOffset};
    openLoRaFishValue(fields[loRaFishTimeField % LORAFISH_TIME_FIELDS]);   // Meck: no UTC offset row
    return LORAFISH_MENU_STAY;
  }
  if (loRaFishPage == 12) {
    // Meck: rows 0 and 1 (screen timeout, brightness) are left out.
    if (loRaFishDisplayOption == 2) {
      loRaFishPage = 8;
      openLoRaFishValue(LoRaFishSetting::Theme);
    } else if (loRaFishDisplayOption == 3 && loRaFishColorDisplay) {
      loRaFishColorField = 0;
      loRaFishPage = 9;
    } else if (loRaFishDisplayOption == 3) {
      loRaFishPage = 15;
      openLoRaFishValue(LoRaFishSetting::MonoDisplayColour);
    } else if (LORAGOTCHI_SPECIES_EDITION && loRaFishDisplayOption == 5) {
      loRaFishPage = 15; openLoRaFishValue(LoRaFishSetting::Species);
    } else if (loRaFishDisplayOption == 4) {
      loRaFishPage = 15;
      openLoRaFishValue(LoRaFishSetting::Rendering);
    }
    return LORAFISH_MENU_STAY;
  }

  if (loRaFishPage == 4) {
    // The overview stays in the main-page route; only Select enters contact browsing.
    loRaFishPage = LORAFISH_DX_CONTACT_PAGE;
    return LORAFISH_MENU_STAY;
  }
  if (loRaFishPage == LORAFISH_DX_CONTACT_PAGE) {
    ContactInfo c;
    uint32_t ack=0,to=0;
    if(loragotchiDXHome.away || loragotchiDXHome.committing) {
      // Recall the exact contact used for the visit, even if ARRIVED confirmation is still pending.
      // This provides a safe recovery path if the final confirmation is lost.
      if (!loRaFishDXDestination(c)) {
        alert("Tank not in contacts", 900);
        return LORAFISH_MENU_STAY;
      }
      alert(the_mesh.recallLoRaFish() ? "Recall queued" : "No active visit",700);
    } else if(!loragotchiDXHome.pending && !loragotchiDXHome.committing) {
      if (!loRaFishDXGetContact(c)) { alert("No fish tanks", 900); return LORAFISH_MENU_STAY; }
      // Sleeping fish stay home.  Recall remains available above so an
      // already-away fish can always be recovered at night.
      if (loRaFishIsSleeping()) {
        alert("Fish is sleeping",900);
        printf("[LFG1 PEER] SEND BLOCKED: local fish is sleeping\n");
        return LORAFISH_MENU_STAY;
      }
      if(!loragotchiDXHome.fishid) {
        loragotchiDXHome.fishid =
            0x4C460000UL ^
            ((uint32_t)fish.ageMinutes << 8) ^
            (uint32_t)fish.rfEvents ^
            (uint32_t)millis();
        if(!loragotchiDXHome.fishid) loragotchiDXHome.fishid=0x4C460001UL;
      }
      loragotchiDXHome.txid=(uint32_t)(millis() ^ loragotchiDXHome.fishid);
      loragotchiDXHome.destinationIndex=loRaFishDXContactIndex;
      LoRaFishText::rawPrefix(loragotchiDXHome.destinationName,
          sizeof(loragotchiDXHome.destinationName), c.name, sizeof(c.name));
      char msg[112]; snprintf(msg,sizeof(msg),"LFG1|REQ|%lu|%lu|%u|%s",
        (unsigned long)loragotchiDXHome.txid,(unsigned long)loragotchiDXHome.fishid,
        (unsigned)fish.evolution,loRaFishProtocolName());
      int r=the_mesh.sendMessage(c,the_mesh.getRTCClock()->getCurrentTime(),0,msg,ack,to);
      loragotchiDXHome.pending=(r>=0);
      if(loragotchiDXHome.pending) {
        memcpy(loragotchiDXHome.destinationKey,c.id.pub_key,PUB_KEY_SIZE);
        loragotchiDXHome.destinationKnown=true;
        memcpy(loRaFishDXDestinationKey, c.id.pub_key, PUB_KEY_SIZE);
        loRaFishDXDestinationKnown = true;
        the_mesh.trackLoRaFishRequest(msg,to);
        loragotchiDXSave();
      }
      printf("[LFG1 M2] REQ TX result=%d to='%s'\n",r,c.name);
      alert(r>=0?"DX request sent":"DX send failed",800);
    }
    return LORAFISH_MENU_STAY;
  }

  if (loRaFishPage == 5) {
    if (!LoRaFishOptions::available(loRaFishOption, loRaFishHasSound, loRaFishCanBreed(), loragotchiDXGuest.present)) {
      loRaFishOption = LoRaFishOption::Advert;
      return LORAFISH_MENU_STAY;  // A disappearing optional action must not select a different action.
    }
    switch (loRaFishOption) {
      case LoRaFishOption::ReturnGuest:
        alert(the_mesh.returnLoRaFishGuest()?"Return queued":"No visitor owner",1100);break;
      case LoRaFishOption::Advert:
        loRaFishAdvertMenu.open(); loRaFishPage = LORAFISH_ADVERT_PAGE; break;
      case LoRaFishOption::Reset:
        loRaFishResetConfirmation.open(); loRaFishPage = LORAFISH_RESET_CONFIRM_PAGE; break;
      case LoRaFishOption::Display:
        loRaFishDisplayOption = 2; loRaFishPage = 12; break;   // Meck: first Display row kept
      case LoRaFishOption::Schedule:
        loRaFishTimeField = 0; loRaFishPage = 10; break;
      case LoRaFishOption::Breed:
        if (breedLoRaFishWithGuest()) {
          loRaFishOption = LoRaFishOption::Advert;   // Meck: the Guess game row is left out
          alert("Egg saved", 1100);
        } else {
          alert("Same species only", 1100);
        }
        break;
      case LoRaFishOption::RF: {   // Meck-P4: Range Check
        uint32_t waitSeconds = 0;
        const uint8_t r = selectLoRaFishRange(millis(), waitSeconds);
        if (r == 2) { char m[24]; snprintf(m, sizeof(m), "Wait %lus", (unsigned long)waitSeconds); alert(m, 1000); }
        else if (r == 3) alert("Check failed", 1000);
        break;
      }
      default: break;   // Meck: Guess game, Sound and GNSS rows are left out
    }
    return LORAFISH_MENU_STAY;
  }

  // Protected design: long press outside Options cannot reset the pet.
  return LORAFISH_MENU_STAY;
}

// ---- Back: LoRagotchi-DX UITask::handleDoubleClick (T-Watch "tap top") ------
static int back() {
  if (dismissLoRaFishNotice()) return LORAFISH_MENU_STAY;
  if (loRaFishAdoptionEligible) { closeLoRaFishAdoption(); return LORAFISH_MENU_STAY; }
  if (loRaFishValuePicker.active()) {
    cancelLoRaFishValue();
    return LORAFISH_MENU_STAY;
  }
  if (loRaFishPage == LORAFISH_ADVERT_PAGE) {
    closeLoRaFishAdvertMenu();
    return LORAFISH_MENU_STAY;
  }
  if (loRaFishPage == LORAFISH_RESET_CONFIRM_PAGE) {
    cancelLoRaFishReset();
    return LORAFISH_MENU_STAY;
  }
  if (loRaFishPage == LORAFISH_RANGE_PAGE) {   // Range Check is a child of Options on Meck-P4
    returnToLoRaFishOptions(LoRaFishOption::RF);
    return LORAFISH_MENU_STAY;
  }
  switch (loRaFishPage) {
    case LORAFISH_DX_CONTACT_PAGE: loRaFishPage = 4; break;
    case 10: returnToLoRaFishOptions(LoRaFishOption::Schedule); break;
    case 12: returnToLoRaFishOptions(LoRaFishOption::Display); break;
    case 8: loRaFishDisplayOption = 2; loRaFishPage = 12; break;
    case 9:
      if (loRaFishNeedsPetSetup) loRaFishPage=LORAFISH_PET_SETUP_PAGE;
      else if (loRaFishNeedsAppearanceSetup) {
        // Meck: back on NEW FISH keeps the colours shown, as the earlier
        // Meck fish builds did, and shows the fish on the aquarium page.
        loRaFishNeedsAppearanceSetup = false;
        loRaFishPage = 0;
        loRaFishSyncDXAppearance();
        saveLoRaFishSettings();
        saveLoRaFish();
        alert("Fish ready!", 700);
        return LORAFISH_MENU_HOME;
      }
      else {loRaFishDisplayOption=3;loRaFishPage=12;} break;
    case LORAFISH_PET_SETUP_PAGE:
      // Meck: back to the Games menu; the aquarium page keeps the setup prompt.
      return LORAFISH_MENU_EXIT;
    case 15: loRaFishDisplayOption = loRaFishColorDisplay ? 4 : (loRaFishValuePicker.key() == LoRaFishSetting::MonoDisplayColour ? 3 : 4); loRaFishPage = 12; break;
    default: return LORAFISH_MENU_EXIT;   // Meck: main pages -> Games menu
  }
  return LORAFISH_MENU_STAY;
}

// Pages the fish screen shows; the aquarium (page 0) is a Meck home page.
static void ensureMenuPage() {
  if (loRaFishAdoptionEligible) return;   // drawLoRaFish shows the adoption screen first
  if (loRaFishValuePicker.active()) return;
  if (loRaFishNeedsPetSetup) {
    if (loRaFishPage != 9) loRaFishPage = LORAFISH_PET_SETUP_PAGE;
    return;
  }
  if (loRaFishNeedsAppearanceSetup) { loRaFishPage = 9; return; }
  switch (loRaFishPage) {
    case 1: case 4: case 5: case 8: case 9: case 10: case 12: case 15:
    case LORAFISH_RESET_CONFIRM_PAGE: case LORAFISH_ADVERT_PAGE: case LORAFISH_DX_CONTACT_PAGE:
      break;
    default:
      loRaFishPage = 1;   // aquarium and the pages Meck leaves out
      break;
  }
}

// Popup box, as LoRaGotchi's UITask draws its alerts.
static void drawAlert(const char* text) {
  char shown[80];
  LoRaFishText::display(shown, sizeof(shown), text, sizeof(shown) - 1);   // as UITask::showAlert
  DisplayDriver& d = menu_display;
  d.setTextSize(1);
  const int y = d.height() / 3;
  const int p = d.height() / 32;
  d.setColor(UIColor::popup_bkg);
  d.fillRect(p, y, d.width() - p*2, y);
  d.setColor(UIColor::popup_txt);
  d.drawRect(p, y, d.width() - p*2, y);
  d.drawTextCentered(d.width() / 2, y + p*3, shown);
}

// Egg adoption, new pet or colour setup pending: prompt on the aquarium page.
static void drawSetupPrompt() {
  DisplayDriver& d = menu_display;
  const char* title = loRaFishAdoptionEligible ? "AQUARIUM EGGS"
      : loRaFishNeedsPetSetup ? "CHOOSE WATER PET" : "NEW FISH";
  drawLoRaFishHeader(d, title, "");
  drawLoRaFishEggSprite(d, d.width() / 2, 22);
  d.setColor(UIColor::secondary_txt);
  d.drawTextCentered(d.width() / 2, 56,
      (loRaFishAdoptionEligible || loRaFishNeedsPetSetup) ? "HOLD: OPEN" : "HOLD: CHOOSE COLOURS");
}

// The aquarium page: drawLoRaFish's page 0 (memorial, egg, aquarium, sleeping)
// without the notices, adoption and picker screens, which are on the fish screen.
static void drawTankPage(DisplayDriver& display) {
  const uint8_t keep = loRaFishPage;
  loRaFishPage = 0;
  if (millis() >= fishReactionUntil) fishReaction=0;
  const bool sleeping = loRaFishIsSleeping();
  if (fish.ageMinutes >= LORAFISH_LIFESPAN_MINUTES) drawLoRaFishMemorial(display);
  else if (fish.ageMinutes < LORAFISH_EGG_MINUTES) drawLoRaFishEgg(display,s_task);
  // DX away state takes priority over the local sleep schedule.
  else if (loragotchiDXHome.away || loragotchiDXGuest.present) drawLoRaFishAquarium(display,s_task);
  else if (sleeping) drawLoRaFishSleeping(display,s_task);
  else drawLoRaFishAquarium(display,s_task);
  loRaFishPage = keep;
}

}  // namespace lfx

// =============================================================================
// Public entry points (LoRaFish.h)
// =============================================================================
using namespace lfx;

static UITask s_host;   // Meck-P4's answers to the engine's UITask calls

// LEG1 egg adoption messages from Meck::loRaFishHandleText (LoRaFishAdoption.h).
bool loragotchiEggMessage(const uint8_t* key, const char* text, char* reply, size_t size) {
  return lfx::loragotchiEggMessage(key, text, reply, size);
}

void loRaFishBegin(const char* nodeName, mesh::RTCClock* rtc) {
  lorafish_lock();
  s_task = &s_host;
  loRaFishRTC = rtc;
  loRaFishMeshNodeName = nodeName;
  beginLoRaFishChannelNotice();
  beginLoRaFishNameNotice();
  loRaFishColorDisplay = true;
  loadLoRaFish();
  loadLoRaFishSettings();
  loadLoRaFishEggReceipt();
  loadLoRaFishIdentity();
  applyLoRaFishTheme();
  loRaFishMonoDisplayNotice = false;   // colour panel
  loRaFishSyncDXAppearance();
  loRaFishBootMs = millis();
  lorafish_unlock();
}

// Pet part of LoRagotchi-DX's UITask::loop (meck_task). Sounds are left out.
// Returns true once when the fish has just come home from a DX visit, so the
// UI can show the aquarium page (as LoRagotchi-DX goes to its aquarium).
bool loRaFishLoop(bool displayOn, bool aquariumOnScreen, bool menuOnScreen) {
  lorafish_lock();
  bool cameHome = false;
  // A hidden/interrupted prompt must never leave a destructive choice armed.
  if (loRaFishPage == LORAFISH_RESET_CONFIRM_PAGE &&
      (!displayOn || !menuOnScreen || alertShowing())) {
    cancelLoRaFishReset();
  }
  serviceLoRaFishAdoption(menuOnScreen && !loRaFishNameNotice && !loRaFishChannelNotice && !loRaFishMonoDisplayNotice);
  tickLoRaFish();
  loRaFishObserveTravelTransitions();
  if (loragotchiDXHome.returned) {
    if (!loRaFishReturnNavigationHandled) {
      loRaFishResetConfirmation.cancel();
      loRaFishAdvertMenu.close();
      loRaFishValuePicker.cancel();
      loRaFishReturnNavigationHandled=true;
      loRaFishPage=0;
      cameHome = true;
    }
  } else {
    loRaFishReturnNavigationHandled=false;
  }

  // Display off does not pause care. Actual meals are limited to one per
  // hour; skipped thresholds never accumulate a backlog.
  consumeLoRaFishMeals(displayOn && aquariumOnScreen && !loRaFishFeeding);
  tickLoRaFishPoop();
  lorafish_unlock();
  return cameHome;
}

void loRaFishFlush() {
  lorafish_lock();
  flushLoRaFish();
  lorafish_unlock();
}

// Bedtime quiet (LoRagotchi-DX v1.2.0): while the pet is asleep, Meck-P4 keeps
// its message tones silent unless the DM sender is a favourite.
bool loRaFishPetSleeping() {
  lorafish_lock();
  const bool asleep = loRaFishIsSleeping();
  lorafish_unlock();
  return asleep;
}

// A control packet arrived (meck_task): counts only replies to a Range Check probe we sent.
void loRaFishOnControlData(const uint8_t* payload, int len) {
  if (!payload || len < 14 || (payload[0] & 0xF0) != 0x90) return;   // CTL_TYPE_NODE_DISCOVER_RESP
  lorafish_lock();
  uint32_t tag;
  memcpy(&tag, &payload[2], 4);
  // payload[1] is the SNR the repeater heard our probe at (x4); the last RX sample is this reply.
  loRaFishRange.onReply(millis(), tag, (int)lorafish_last_rssi, (int)(lorafish_last_snr * 4.0f),
                        (int)(int8_t)payload[1]);
  lorafish_unlock();
}

// LoRagotchi-DX UITask::handleLoRaFishMessage (without jumping to the aquarium).
void loRaFishOnMessage() {
  lorafish_lock();
  fish.messages++;
  reactLoRaFish(1);
  // Passive counters stay in RAM until the next checkpoint or immediate care save.
  lorafish_unlock();
}

// LoRagotchi-DX UITask::onDiscoveredContact -> notify(newContactMessage).
void loRaFishOnContactAdvert() {
  lorafish_lock();
  reactLoRaFish(3);
  lorafish_unlock();
}

// LoRagotchi-DX UITask::notify(ack).
void loRaFishOnAck() {
  lorafish_lock();
  fish.txAcks++;
  reactLoRaFish(2);
  lorafish_unlock();
}

// ---- Drawing (LVGL task, with the fish lock held by LoRaFishP4.cpp) ----------

// The aquarium home page: the Aquarium scenery, then LoRaGotchi's page 0 over
// it (pet, visitor, food, poop, status line). Returns ms until the next frame.
int loRaFishRenderAquarium(LoRaFishP4Surface* s) {
  if (!s || !s->buf) return 1000;
  LoRaFishAquariumArt::drawScene(s, (uint32_t)millis());
  if (loRaFishTankNeedsMenu()) {
    // Egg adoption, new pet or colour setup pending: the prompt over the tank,
    // laid out as a fish screen page in the middle of the tank.
    LoRaFishP4Surface m = *s;
    m.vw = 128; m.vh = 64;
    m.scale = (float)s->aw / 128.0f;
    if (m.scale * 64 > s->ah) m.scale = (float)s->ah / 64.0f;
    m.ox = s->ox + (int)((s->aw - 128 * m.scale) / 2);
    m.oy = s->oy + (int)((s->ah - 64 * m.scale) / 2);
    LoRaFishAquariumArt::dim(s, m.ox, m.oy, (int)(128 * m.scale), (int)(64 * m.scale));
    menu_display.bind(&m);
    drawSetupPrompt();
    menu_display.bind(nullptr);
    return 1000;
  }
  tank_display.bind(s);
  {
    // A darker strip behind the status line, from the footer line down, so
    // its text reads over the sand.
    const int y0 = tank_display.mapY(64 - 15);
    LoRaFishAquariumArt::dim(s, s->ox, y0, s->aw, s->oy + s->ah - y0, .55f);
  }
  drawTankPage(tank_display);
  tank_display.bind(nullptr);
  return 50;   // about 20 frames a second
}

// The fish screen (Games > LoRaGotchi). Returns ms until the next frame.
int loRaFishRenderMenu(LoRaFishP4Surface* s) {
  if (!s || !s->buf) return 1000;
  ensureMenuPage();
  menu_display.bind(s);
  menu_display.startFrame();
  drawLoRaFish(menu_display, s_task);
  drawFooterHint("<tap back", "tap forward>", UIColor::secondary_txt);
  menu_display.bind(nullptr);
  if (loRaFishChannelNotice || loRaFishNameNotice) return 2000;
  if (loRaFishPage == 4 || loRaFishPage == LORAFISH_DX_CONTACT_PAGE) return 1000;  // DX status
  if (loRaFishPage == LORAFISH_PET_SETUP_PAGE || loRaFishPage == 9) return 100;   // the pet preview swims
  if (loRaFishPage == LORAFISH_RANGE_PAGE) return 500;  // countdown while listening
  return 1000;
}

bool loRaFishTankNeedsSetup() { return loRaFishTankNeedsMenu(); }

// ---- Input (meck_task, with the fish lock held by LoRaFishP4.cpp) -------------

bool loRaFishAquariumHold() {
  if (loRaFishTankNeedsMenu()) return true;   // open the fish screen
  if (loRaFishPoopCount > 0 && !loRaFishCleaning) {
    startLoRaFishCleaning();
    alert("Cleaning tank!", 450);
  }
  return false;
}

void loRaFishOpenMenu() {
  // As LoRagotchi-DX's setCurrScreen: a hidden screen keeps no choice armed.
  loRaFishResetConfirmation.cancel();
  loRaFishAdvertMenu.close();
  loRaFishValuePicker.cancel();
  if (!loRaFishTankNeedsMenu()) loRaFishPage = 1;
  ensureMenuPage();
}

// Touch on the fish screen, in the page's virtual coordinates (128 x 64):
// the header row = back one level, right half = next, left half = previous.
int loRaFishMenuTap(int vx, int vy) {
  if (vy < 16) return back();                               // header: back one level
  if (vx >= 64) { click(false); return LORAFISH_MENU_STAY; }  // right half: next
  // Left half: previous (LoRagotchi-DX handleWatchTouch, TW_TAP_LEFT).
  if (dismissLoRaFishNotice()) return LORAFISH_MENU_STAY;
  if (loRaFishAdoptionEligible) { click(true); return LORAFISH_MENU_STAY; }
  if (!(watchValueStep(true) || watchListStep(true) || watchFieldStep(true) || watchPageStep(true)))
    click(true);                                            // no watch step on this page
  return LORAFISH_MENU_STAY;
}

int loRaFishMenuSwipe(int dx, int dy) {
  if (dismissLoRaFishNotice()) return LORAFISH_MENU_STAY;
  if (loRaFishAdoptionEligible) return LORAFISH_MENU_STAY;    // swipes do nothing here
  if (abs(dx) > abs(dy)) {
    watchPageStep(dx > 0);                                  // swipe left = next page
  } else {
    const bool previous = dy < 0;                           // swipe up = previous
    if (!watchValueStep(previous) && !watchListStep(previous)) watchFieldStep(previous);
  }
  return LORAFISH_MENU_STAY;
}

int loRaFishMenuHold() { return hold(); }

// K270 keys on the fish screen: Left / Right = tap left / right half,
// Up / Down = swipe up / down (move in a list or field), Enter = hold (the
// page's select action), Esc = back.
int loRaFishMenuKey(LoRaFishKey key) {
  switch (key) {
    case LoRaFishKey::Left:  return loRaFishMenuTap(0, 32);
    case LoRaFishKey::Right: return loRaFishMenuTap(127, 32);
    case LoRaFishKey::Up:    return loRaFishMenuSwipe(0, -1);
    case LoRaFishKey::Down:  return loRaFishMenuSwipe(0, 1);
    case LoRaFishKey::Enter: return hold();
    case LoRaFishKey::Back:  return back();
  }
  return LORAFISH_MENU_STAY;
}

// =============================================================================
// Meck Garmin: the watch shows the tank and the fish screen itself
// (meck_task, from MeckCompanion's watch commands; they take the fish lock).
// =============================================================================

// The watch is (or isn't) showing the fish screen. While it is, the rows the
// watch leaves out are hidden, and a highlight on one of them moves on.
void loRaFishSetWatchDriving(bool on) {
  lorafish_lock();
  const bool was = s_watchDriving;
  s_watchDriving = on;
  if (on && !was && loRaFishDisplayOptionHidden(loRaFishDisplayOption)) stepDisplayOption(false);
  lorafish_unlock();
}

// A watch button. kind 0: a fish screen key (LoRaFishKey 0-5); kind 1: open
// the fish screen; kind 2: long press on the tank; kind 3: change main page
// as a sideways swipe (key 1 next, 0 previous). Returns LORAFISH_MENU_STAY,
// _EXIT or _HOME, or 3 when a long press on the tank needs the fish screen.
int loRaFishWatchInput(uint8_t kind, uint8_t key) {
  int r = LORAFISH_MENU_STAY;
  lorafish_lock();
  switch (kind) {
    case 0:
      if (key <= (uint8_t)LoRaFishKey::Back) r = loRaFishMenuKey((LoRaFishKey)key);
      break;
    case 1:
      loRaFishOpenMenu();
      break;
    case 2:
      if (loRaFishAquariumHold()) r = 3;
      break;
    case 3:
      r = loRaFishMenuSwipe(key ? -1 : 1, 0);
      break;
    default:
      break;
  }
  lorafish_unlock();
  return r;
}

// One page for the watch: what 0 = the tank, 1 = the fish screen. start = 0
// records the page afresh; later calls carry on from item `start` of the same
// recording. Writes [what][start][total][flags][page][poop][cleanPct][feedPct]
// then as many items as fit in max bytes:
//   1 text      [1][x][y][role][len][utf-8 bytes]
//   2 animal    [2][x][y][right | stage << 1][species:2][body:2][fins:2][eyes:2]
//   3 egg       [3][x][topY][progress][tint:2][mystery][hatch + 1]
//   4 memorial  [4][x][topY][variant][ornament:2]
//   5 alert     [5][len][utf-8 bytes]   (first, while a pop-up message shows)
// Positions are LoRaGotchi page pixels (128 x 64), sent as signed bytes.
// Colours are RGB565, low byte first. flags: 1 the tank needs the fish
// screen (egg adoption or new pet setup), 2 asleep, 4 cleaning, 8 feeding,
// 16 the pet is away on a visit. Returns the bytes written.
int loRaFishWatchPage(uint8_t what, uint8_t start, uint8_t* out, int max) {
  static uint8_t s_what = 0xFF;
  static char s_alert[80];
  if (!out || max < 8) return 0;
  lorafish_lock();
  WatchCapture& cap = watch_capture;
  if (start == 0 || s_what != what) {
    start = 0;
    s_what = what;
    cap.reset();
    s_alert[0] = 0;
    if (!lorafish_host_toast_copy(s_alert, sizeof(s_alert))) s_alert[0] = 0;
    if (what == 0) {
      if (loRaFishTankNeedsMenu()) {
        // The prompt the P4 shows over its tank (drawSetupPrompt), recorded.
        const char* title = loRaFishAdoptionEligible ? "AQUARIUM EGGS"
            : loRaFishNeedsPetSetup ? "CHOOSE WATER PET" : "NEW FISH";
        cap.setCursor(0, 0);
        cap.print(title);
        drawLoRaFishEggSprite(cap, cap.width() / 2, 22);
      } else {
        drawTankPage(cap);
      }
    } else {
      ensureMenuPage();
      drawLoRaFish(cap, s_task);
    }
  }
  uint8_t flags = 0;
  if (loRaFishTankNeedsMenu()) flags |= 1;
  if (loRaFishIsSleeping()) flags |= 2;
  if (loRaFishCleaning) flags |= 4;
  if (loRaFishFeeding) flags |= 8;
  if (loragotchiDXHome.away || loragotchiDXHome.committing) flags |= 16;
  const unsigned long now = millis();
  unsigned cleanPct = 0, feedPct = 0;
  if (loRaFishCleaning) {
    const unsigned long e = now - loRaFishCleaningStarted;
    cleanPct = e >= LORAFISH_CLEAN_MS ? 100 : (unsigned)(e * 100UL / LORAFISH_CLEAN_MS);
  }
  if (loRaFishFeeding) {
    const unsigned long e = now - loRaFishFeedStarted;
    feedPct = e >= LORAFISH_FEED_DONE_MS ? 100 : (unsigned)(e * 100UL / LORAFISH_FEED_DONE_MS);
  }
  int i = 0;
  out[i++] = what;
  out[i++] = start;
  out[i++] = (uint8_t)cap.count;
  out[i++] = flags;
  out[i++] = loRaFishPage;
  out[i++] = loRaFishPoopCount;
  out[i++] = (uint8_t)cleanPct;
  out[i++] = (uint8_t)feedPct;
  auto s8 = [](int v) -> uint8_t { return (uint8_t)(int8_t)(v < -128 ? -128 : (v > 127 ? 127 : v)); };
  if (start == 0 && s_alert[0]) {
    const int n = (int)strlen(s_alert);
    if (i + 2 + n <= max) { out[i++] = 5; out[i++] = (uint8_t)n; memcpy(out + i, s_alert, n); i += n; }
  }
  for (int k = start; k < cap.count; ++k) {
    const WatchCapture::Item& it = cap.items[k];
    int need = 0;
    switch (it.kind) {
      case WatchCapture::Text: need = 5 + (int)strlen(it.text); break;
      case WatchCapture::Creature: need = 12; break;
      case WatchCapture::Egg: need = 8; break;
      case WatchCapture::Memorial: need = 6; break;
      default: need = 0; break;
    }
    if (need == 0) continue;
    if (i + need > max) break;
    out[i++] = it.kind;
    out[i++] = s8(it.x);
    out[i++] = s8(it.y);
    switch (it.kind) {
      case WatchCapture::Text: {
        const int n = (int)strlen(it.text);
        out[i++] = it.a;
        out[i++] = (uint8_t)n;
        memcpy(out + i, it.text, n);
        i += n;
        break;
      }
      case WatchCapture::Creature:
        out[i++] = it.a;
        out[i++] = (uint8_t)(it.b & 0xFF); out[i++] = (uint8_t)(it.b >> 8);
        out[i++] = (uint8_t)(it.c & 0xFF); out[i++] = (uint8_t)(it.c >> 8);
        out[i++] = (uint8_t)(it.d & 0xFF); out[i++] = (uint8_t)(it.d >> 8);
        out[i++] = (uint8_t)(it.e & 0xFF); out[i++] = (uint8_t)(it.e >> 8);
        break;
      case WatchCapture::Egg:
        out[i++] = it.a;
        out[i++] = (uint8_t)(it.b & 0xFF); out[i++] = (uint8_t)(it.b >> 8);
        out[i++] = (uint8_t)it.c;
        out[i++] = (uint8_t)it.d;
        break;
      case WatchCapture::Memorial:
        out[i++] = it.a;
        out[i++] = (uint8_t)(it.b & 0xFF); out[i++] = (uint8_t)(it.b >> 8);
        break;
      default:
        break;
    }
  }
  lorafish_unlock();
  return i;
}

#endif  // CONFIG_MECK_LORAFISH