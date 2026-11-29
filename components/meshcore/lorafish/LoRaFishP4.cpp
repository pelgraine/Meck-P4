// =============================================================================
// LoRaFishP4.cpp -- LoRaGotchi on the Meck-P4 screen (CONFIG_MECK_LORAFISH).
//
//   - the aquarium home page: a canvas under the page header, drawn by
//     loRaFishRenderAquarium (the Aquarium scenery and the pet); a long
//     press cleans the tank, or opens the fish screen when an egg or a new
//     pet is waiting (as the watch's hold on the tank);
//   - the fish screen (Games > LoRaGotchi): LoRaGotchi's menus drawn by
//     loRaFishRenderMenu; taps, swipes and holds as on the watch, and the
//     K270: arrows move, Enter is the hold action, Esc is back;
//   - the fish lock, and the meck_task side: the pet loop and the menu input
//     (which can send DX visit messages, so it runs where the mesh runs).
// =============================================================================
#include "sdkconfig.h"

#if CONFIG_MECK_LORAFISH

#include <stdio.h>
#include <string.h>
#include "lvgl.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "meck.h"
#include "MeckGBC.h"
#include "LoRaFishP4.h"
#include "LoRaFish.h"
#include "LoRaFishAquariumArt.h"
#include "LoRaFishMesh.h"
#include "LoRaFishBedtime.h"

extern "C" bool meck_ui_lorafish_page_showing(void);
extern "C" bool meck_screen_is_off(void);
extern "C" void meck_ui_show_lorafish_page(void);
extern "C" void lock_screen_scroll(lv_obj_t *scr);
extern "C" uint16_t meck_battery_get_mv(void);
extern "C" {
    extern lv_font_t meck_montserrat_24;
    extern lv_font_t meck_montserrat_28;
}

static inline uint32_t now_ms() { return (uint32_t)(esp_timer_get_time() / 1000); }

// ---- The fish lock -----------------------------------------------------------
static SemaphoreHandle_t fish_mutex() {
    static SemaphoreHandle_t m = xSemaphoreCreateRecursiveMutex();
    return m;
}
extern "C" void lorafish_lock(void)   { xSemaphoreTakeRecursive(fish_mutex(), portMAX_DELAY); }
extern "C" void lorafish_unlock(void) { xSemaphoreGiveRecursive(fish_mutex()); }

// ---- Drawing helpers ----------------------------------------------------------
extern "C" void lorafish_p4_fill(LoRaFishP4Surface* s, int x, int y, int w, int h, uint16_t c) {
    if (!s || !s->buf) return;
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > s->bw) w = s->bw - x;
    if (y + h > s->bh) h = s->bh - y;
    if (w <= 0 || h <= 0) return;
    for (int Y = y; Y < y + h; ++Y) {
        uint16_t* row = s->buf + Y * s->bw + x;
        for (int X = 0; X < w; ++X) row[X] = c;
    }
}

// Montserrat sized to LoRaGotchi's 8-pixel text line at this scale.
static const lv_font_t* font_for(const LoRaFishP4Surface* s, int size) {
    static const lv_font_t* const fonts[] = {
        &lv_font_montserrat_14, &lv_font_montserrat_16, &lv_font_montserrat_18,
        &lv_font_montserrat_20, &lv_font_montserrat_22, &lv_font_montserrat_24,
        &lv_font_montserrat_26, &lv_font_montserrat_28, &lv_font_montserrat_30,
        &lv_font_montserrat_36, &lv_font_montserrat_48,
    };
    const int want = (int)(8.0f * s->scale * (size < 1 ? 1 : size)) + 2;
    const lv_font_t* best = fonts[0];
    for (size_t i = 0; i < sizeof(fonts) / sizeof(fonts[0]); ++i) {
        if (lv_font_get_line_height(fonts[i]) <= want) best = fonts[i];
    }
    return best;
}

extern "C" int lorafish_p4_text_width(LoRaFishP4Surface* s, const char* text, int size) {
    if (!s || !text) return 0;
    return (int)lv_text_get_width(text, (uint32_t)strlen(text), font_for(s, size), 0);
}

extern "C" void lorafish_p4_text(LoRaFishP4Surface* s, int x, int y, const char* text, uint16_t c, int size) {
    if (!s || !s->buf || !s->canvas || !text || !text[0]) return;
    const lv_font_t* f = font_for(s, size);
    const int lh = lv_font_get_line_height(f);
    const int cell = (int)(8.0f * s->scale * (size < 1 ? 1 : size));
    const int w = lorafish_p4_text_width(s, text, size);
    lv_layer_t layer;
    lv_canvas_init_layer((lv_obj_t*)s->canvas, &layer);
    lv_draw_label_dsc_t d;
    lv_draw_label_dsc_init(&d);
    d.text = text;
    d.font = f;
    d.color = lv_color_make((uint8_t)(((c >> 11) & 31) * 255 / 31), (uint8_t)(((c >> 5) & 63) * 255 / 63),
                            (uint8_t)((c & 31) * 255 / 31));
    d.flag = LV_TEXT_FLAG_EXPAND;
    lv_area_t a;
    a.x1 = x;
    a.y1 = y - (lh - cell) / 2;
    a.x2 = x + w + 2;
    a.y2 = a.y1 + lh;
    lv_draw_label(&layer, &d, &a);
    lv_canvas_finish_layer((lv_obj_t*)s->canvas, &layer);
}

// ---- What the engine asks of Meck ---------------------------------------------
extern "C" uint16_t lorafish_host_battery_mv(void) { return meck_battery_get_mv(); }
// (lorafish_host_unread_count is in MeckUI.cpp, beside the home MSG counter.)

// Toasts: the engine's alerts ("Cleaning tank!", "Advert queued!"). They can
// be raised on meck_task, so the text is handed over and shown by the timer.
static char s_toast_text[80];
static volatile uint32_t s_toast_until = 0;
static volatile bool s_toast_new = false;
static lv_obj_t* s_toast_lbl = NULL;
static portMUX_TYPE s_toast_mux = portMUX_INITIALIZER_UNLOCKED;

extern "C" void lorafish_host_toast(const char* text, int ms) {
    if (!text) return;
    taskENTER_CRITICAL(&s_toast_mux);
    strncpy(s_toast_text, text, sizeof(s_toast_text) - 1);
    s_toast_text[sizeof(s_toast_text) - 1] = 0;
    s_toast_until = now_ms() + (uint32_t)(ms < 600 ? 600 : ms) + 600;   // a little longer than the watch: a bigger screen
    s_toast_new = true;
    taskEXIT_CRITICAL(&s_toast_mux);
}
extern "C" bool lorafish_host_toast_showing(void) {
    return (int32_t)(s_toast_until - now_ms()) > 0;
}
extern "C" bool lorafish_host_toast_copy(char* out, size_t size) {
    if (!out || size == 0) return false;
    bool showing;
    taskENTER_CRITICAL(&s_toast_mux);
    showing = (int32_t)(s_toast_until - now_ms()) > 0;
    if (showing) {
        strncpy(out, s_toast_text, size - 1);
        out[size - 1] = 0;
    }
    taskEXIT_CRITICAL(&s_toast_mux);
    return showing;
}

static void toast_service() {
    if (s_toast_new) {
        char text[80];
        taskENTER_CRITICAL(&s_toast_mux);
        memcpy(text, s_toast_text, sizeof(text));
        s_toast_new = false;
        taskEXIT_CRITICAL(&s_toast_mux);
        if (!s_toast_lbl) {
            s_toast_lbl = lv_label_create(lv_layer_top());
            lv_obj_set_style_bg_color(s_toast_lbl, lv_color_make(20, 40, 60), 0);
            lv_obj_set_style_bg_opa(s_toast_lbl, LV_OPA_COVER, 0);
            lv_obj_set_style_text_color(s_toast_lbl, lv_color_white(), 0);
            lv_obj_set_style_pad_all(s_toast_lbl, 14, 0);
            lv_obj_set_style_radius(s_toast_lbl, 12, 0);
            lv_obj_set_style_border_width(s_toast_lbl, 1, 0);
            lv_obj_set_style_border_color(s_toast_lbl, lv_color_make(60, 110, 150), 0);
            lv_obj_set_style_text_font(s_toast_lbl, &meck_montserrat_24, 0);
        }
        lv_label_set_text(s_toast_lbl, text);
        lv_obj_align(s_toast_lbl, LV_ALIGN_BOTTOM_MID, 0, -60);
        lv_obj_clear_flag(s_toast_lbl, LV_OBJ_FLAG_HIDDEN);
    }
    if (s_toast_lbl && !lorafish_host_toast_showing() &&
        !lv_obj_has_flag(s_toast_lbl, LV_OBJ_FLAG_HIDDEN)) {
        lv_obj_add_flag(s_toast_lbl, LV_OBJ_FLAG_HIDDEN);
    }
}

// ---- Input queue: LVGL task -> meck_task ----------------------------------------
enum class InputType : uint8_t { Tap, Swipe, Hold, Key };
struct Input { InputType type; int16_t a, b; };
static Input s_in[16];
static volatile uint8_t s_in_head = 0, s_in_tail = 0;
static portMUX_TYPE s_in_mux = portMUX_INITIALIZER_UNLOCKED;

static void queue_input(InputType t, int a, int b) {
    taskENTER_CRITICAL(&s_in_mux);
    const uint8_t next = (uint8_t)((s_in_head + 1) % 16);
    if (next != s_in_tail) {   // full: drop the newest
        s_in[s_in_head] = Input{ t, (int16_t)a, (int16_t)b };
        s_in_head = next;
    }
    taskEXIT_CRITICAL(&s_in_mux);
}
static bool take_input(Input& out) {
    bool got = false;
    taskENTER_CRITICAL(&s_in_mux);
    if (s_in_tail != s_in_head) {
        out = s_in[s_in_tail];
        s_in_tail = (uint8_t)((s_in_tail + 1) % 16);
        got = true;
    }
    taskEXIT_CRITICAL(&s_in_mux);
    return got;
}

// Results back to the LVGL task.
static volatile int  s_menu_result = LORAFISH_MENU_STAY;   // last EXIT / HOME from an input
static volatile bool s_came_home = false;                   // fish came home from a DX visit
static volatile bool s_menu_dirty = false;                  // redraw the fish screen now
// What is on screen (LVGL task -> meck_task).
static volatile bool s_tank_visible = false;
static volatile bool s_menu_visible = false;
// What the Meck Garmin watch shows (meck_task only): until when, ms.
static uint32_t s_watch_tank_until = 0;
static uint32_t s_watch_menu_until = 0;
static bool s_watch_driving = false;

extern "C" void lorafish_watch_showing(bool tank, bool menu) {
    const uint32_t until = now_ms() + 3000;
    if (tank) s_watch_tank_until = until;
    if (menu) s_watch_menu_until = until;
}

// ---- Bedtime quiet ----------------------------------------------------------------
static volatile bool s_pet_asleep = false;
static volatile bool s_dm_tone_ok = false;
extern "C" void lorafish_note_dm(bool sender_is_favourite) {
    if (LoRaFishBedtime::quiet(s_pet_asleep, sender_is_favourite)) return;
    s_dm_tone_ok = true;
}
extern "C" bool lorafish_dm_tone_allowed(void) {
    const bool ok = s_dm_tone_ok;
    s_dm_tone_ok = false;
    return ok;
}
extern "C" bool lorafish_channel_tone_allowed(void) {
    return !LoRaFishBedtime::quiet(s_pet_asleep, false);   // channels have no favourites
}

// ---- meck_task side -------------------------------------------------------------
extern "C" void lorafish_app_begin(const char* node_name, void* rtc_clock) {
    loragotchiDXLoad();   // DX visit state (every boot brings the fish home)
    loRaFishBegin(node_name, (mesh::RTCClock*)rtc_clock);
}

extern "C" void lorafish_app_service(void) {
    Input in;
    while (take_input(in)) {
        int r = LORAFISH_MENU_STAY;
        lorafish_lock();
        switch (in.type) {
            case InputType::Tap:   r = loRaFishMenuTap(in.a, in.b); break;
            case InputType::Swipe: r = loRaFishMenuSwipe(in.a, in.b); break;
            case InputType::Hold:  r = loRaFishMenuHold(); break;
            case InputType::Key:   r = loRaFishMenuKey((LoRaFishKey)in.a); break;
        }
        lorafish_unlock();
        if (r != LORAFISH_MENU_STAY) s_menu_result = r;
        s_menu_dirty = true;
    }
    // The watch counts as a screen: feeding shows on its tank, and the fish
    // screen rules (egg adoption, reset confirmation) apply while it shows them.
    const uint32_t tnow = now_ms();
    const bool watch_tank = (int32_t)(s_watch_tank_until - tnow) > 0;
    const bool watch_menu = (int32_t)(s_watch_menu_until - tnow) > 0;
    if (watch_menu != s_watch_driving) {
        s_watch_driving = watch_menu;
        loRaFishSetWatchDriving(watch_menu);
    }
    if (loRaFishLoop(true, s_tank_visible || watch_tank, s_menu_visible || watch_menu)) s_came_home = true;
    s_pet_asleep = loRaFishPetSleeping();

    // TEMPORARY memory check (fish build only): every 3 s, the chip's own RAM
    // (free / largest block / lowest ever), the DMA-capable part of it, PSRAM,
    // and whether the tank or fish screen is being drawn.
    static uint32_t s_mem_next = 0;
    const uint32_t t = now_ms();
    if ((int32_t)(t - s_mem_next) >= 0) {
        s_mem_next = t + 3000;
        printf("LoRaFish mem: int free=%u big=%u min=%u | dma free=%u big=%u | psram free=%u | tank=%d menu=%d\n",
               (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
               (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
               (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
               (unsigned)heap_caps_get_free_size(MALLOC_CAP_DMA),
               (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_DMA),
               (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
               (int)s_tank_visible, (int)s_menu_visible);
    }
}

extern "C" void lorafish_app_flush(void) { loRaFishFlush(); }

// ---- The aquarium page -------------------------------------------------------------
static lv_obj_t* s_tank_canvas = NULL;
static uint16_t* s_tank_buf = NULL;
static LoRaFishP4Surface s_tank_surf;
static uint32_t s_tank_next = 0;

// ---- The fish screen ----------------------------------------------------------------
static lv_obj_t* s_menu_scr = NULL;
static lv_obj_t* s_menu_canvas = NULL;
static uint16_t* s_menu_buf = NULL;
static LoRaFishP4Surface s_menu_surf;
static uint32_t s_menu_next = 0;
static bool s_menu_gesture = false;   // a swipe just happened: skip its click

static lv_timer_t* s_timer = NULL;

static void free_buf(uint16_t** b) {
    if (*b) { heap_caps_free(*b); *b = NULL; }
}

static void on_tank_canvas_delete(lv_event_t* e) {
    (void)e;
    s_tank_canvas = NULL;
    s_tank_surf.buf = NULL;
    s_tank_surf.canvas = NULL;
    free_buf(&s_tank_buf);
    LoRaFishAquariumArt::releaseScene();
}

static void on_tank_long_press(lv_event_t* e) {
    (void)e;
    lorafish_lock();
    const bool open = loRaFishAquariumHold();
    lorafish_unlock();
    s_tank_next = 0;
    if (open) lorafish_ui_open_menu();
}

static void timer_cb(lv_timer_t* t);

// Enter on the aquarium page: when the Choose Water Pet (or egg) prompt is
// showing, open the fish screen as the long press does. Otherwise the key is
// left to Meck's home navigation.
extern "C" bool lorafish_ui_tank_enter(void) {
    lorafish_lock();
    const bool prompt = loRaFishTankNeedsSetup();
    lorafish_unlock();
    if (prompt) lorafish_ui_open_menu();
    return prompt;
}

static void ensure_timer() {
    if (!s_timer) s_timer = lv_timer_create(timer_cb, 20, NULL);
}

extern "C" void lorafish_ui_create_page(void* tile_v) {
    lv_obj_t* tile = (lv_obj_t*)tile_v;
    if (!tile) return;
    const int32_t W = lv_display_get_horizontal_resolution(NULL);
    const int32_t H = lv_display_get_vertical_resolution(NULL);
    const bool landscape = W > H;
    const int top = landscape ? 84 : 100;          // under the title, clock and battery
    const int side = 20, bottom = landscape ? 16 : 20;
    const int w = (int)W - 2 * side, h = (int)H - top - bottom;
    if (w <= 0 || h <= 0) return;
    // The picture buffer is taken only while the page is on screen (see
    // tank_acquire / tank_release); until then the canvas stays hidden.
    free_buf(&s_tank_buf);
    s_tank_canvas = lv_canvas_create(tile);
    lv_obj_add_flag(s_tank_canvas, LV_OBJ_FLAG_HIDDEN);
    lv_obj_set_pos(s_tank_canvas, side, top);
    lv_obj_set_style_radius(s_tank_canvas, 18, 0);
    lv_obj_set_style_clip_corner(s_tank_canvas, true, 0);
    lv_obj_add_flag(s_tank_canvas, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_add_event_cb(s_tank_canvas, on_tank_long_press, LV_EVENT_LONG_PRESSED, NULL);
    lv_obj_add_event_cb(s_tank_canvas, on_tank_canvas_delete, LV_EVENT_DELETE, NULL);

    // The pet's coordinates: the same size of fish in both orientations.
    LoRaFishP4Surface& s = s_tank_surf;
    s.buf = NULL; s.bw = w; s.bh = h; s.canvas = s_tank_canvas;
    s.ox = 0; s.oy = 0; s.aw = w; s.ah = h;
    const float base = landscape ? h * 1.13f : (float)w;
    s.scale = base / 128.0f;
    s.vw = (int)(w / s.scale); s.vh = 64;
    s.landscape = landscape;
    s_tank_next = 0;
    ensure_timer();
}

// Take the tank's PSRAM only while the page is on screen with the screen on.
static bool tank_acquire() {
    if (!s_tank_canvas) return false;
    if (s_tank_buf) return true;
    static bool s_warned = false;
    const int w = s_tank_surf.bw, h = s_tank_surf.bh;
    s_tank_buf = (uint16_t*)heap_caps_calloc((size_t)w * h, 2, MALLOC_CAP_SPIRAM);
    if (!s_tank_buf) {
        if (!s_warned) printf("LoRaFish: no memory for the tank canvas (%dx%d)\n", w, h);
        s_warned = true;
        return false;
    }
    s_warned = false;
    lv_canvas_set_buffer(s_tank_canvas, s_tank_buf, w, h, LV_COLOR_FORMAT_RGB565);
    s_tank_surf.buf = s_tank_buf;
    lv_obj_clear_flag(s_tank_canvas, LV_OBJ_FLAG_HIDDEN);
    s_tank_next = 0;
    return true;
}

// Give the tank's PSRAM back (picture and scenery layers) when the page is
// left or the screen goes off. The canvas is hidden first so LVGL never
// draws from the freed buffer.
static void tank_release() {
    if (s_tank_canvas) {
        lv_obj_add_flag(s_tank_canvas, LV_OBJ_FLAG_HIDDEN);
        const void* src = lv_image_get_src(s_tank_canvas);
        if (src) lv_image_cache_drop(src);
    }
    s_tank_surf.buf = NULL;
    free_buf(&s_tank_buf);
    LoRaFishAquariumArt::releaseScene();
}

extern "C" void lorafish_ui_page_destroyed(void) {
    // The canvas was deleted with the home screen (its DELETE event freed the
    // buffer); nothing else to do but forget it.
    s_tank_canvas = NULL;
    s_tank_surf.buf = NULL;
    s_tank_surf.canvas = NULL;
    s_tank_visible = false;
}

extern "C" void lorafish_ui_set_page_visible(bool visible) { s_tank_visible = visible; }

// ---- Fish screen building ---------------------------------------------------------
static void on_menu_canvas_delete(lv_event_t* e) {
    (void)e;
    s_menu_canvas = NULL;
    s_menu_surf.buf = NULL;
    s_menu_surf.canvas = NULL;
    free_buf(&s_menu_buf);
}

static void on_menu_back(lv_event_t* e) {
    (void)e;
    queue_input(InputType::Key, (int)LoRaFishKey::Back, 0);
}

static void menu_point(int& vx, int& vy) {
    lv_point_t p;
    lv_indev_get_point(lv_indev_active(), &p);
    lv_area_t a;
    lv_obj_get_coords(s_menu_canvas, &a);
    const float sc = s_menu_surf.scale;
    vx = (int)((p.x - a.x1 - s_menu_surf.ox) / sc);
    vy = (int)((p.y - a.y1 - s_menu_surf.oy) / sc);
}

static void on_menu_pressed(lv_event_t* e) { (void)e; s_menu_gesture = false; }

static void on_menu_click(lv_event_t* e) {
    (void)e;
    if (s_menu_gesture) return;   // the end of a swipe, not a tap
    int vx, vy;
    menu_point(vx, vy);
    queue_input(InputType::Tap, vx, vy);
}

static void on_menu_long(lv_event_t* e) {
    (void)e;
    if (s_menu_gesture) return;
    queue_input(InputType::Hold, 0, 0);
}

static void on_menu_gesture(lv_event_t* e) {
    (void)e;
    const lv_dir_t d = lv_indev_get_gesture_dir(lv_indev_active());
    int dx = 0, dy = 0;
    if (d == LV_DIR_LEFT) dx = -1;
    else if (d == LV_DIR_RIGHT) dx = 1;
    else if (d == LV_DIR_TOP) dy = -1;
    else if (d == LV_DIR_BOTTOM) dy = 1;
    else return;
    s_menu_gesture = true;
    queue_input(InputType::Swipe, dx, dy);
}

static void build_menu_screen() {
    const int32_t W = lv_display_get_horizontal_resolution(NULL);
    const int32_t H = lv_display_get_vertical_resolution(NULL);
    s_menu_scr = lv_obj_create(NULL);
    lock_screen_scroll(s_menu_scr);
    lv_obj_set_style_bg_color(s_menu_scr, lv_color_black(), 0);

    // Back button and title, as the Games menu.
    lv_obj_t* back = lv_button_create(s_menu_scr);
    lv_obj_set_size(back, 80, 50);
    lv_obj_set_pos(back, 10, 25);
    lv_obj_set_style_bg_opa(back, 0, 0);
    lv_obj_t* back_lbl = lv_label_create(back);
    lv_label_set_text(back_lbl, LV_SYMBOL_LEFT);
    lv_obj_set_style_text_color(back_lbl, lv_palette_main(LV_PALETTE_GREEN), 0);
    lv_obj_set_style_text_font(back_lbl, &meck_montserrat_24, 0);
    lv_obj_center(back_lbl);
    lv_obj_add_event_cb(back, on_menu_back, LV_EVENT_CLICKED, NULL);
    lv_obj_t* title = lv_label_create(s_menu_scr);
    lv_label_set_text(title, "LoRaGotchi");
    lv_obj_set_style_text_color(title, lv_palette_main(LV_PALETTE_GREEN), 0);
    lv_obj_set_style_text_font(title, &meck_montserrat_28, 0);
    lv_obj_align(title, LV_ALIGN_TOP_LEFT, 100, 28);

    // The page: 128 x 64 LoRaGotchi pixels, plus the hint line under it.
    const int top = 100;
    float sc = (float)(W - 40) / 128.0f;
    const float maxByH = (float)(H - top - 30) / 76.0f;
    if (sc > maxByH) sc = maxByH;
    if (sc > 5.0f) sc = 5.0f;
    sc = (float)(int)sc;   // whole pixels keep LoRaGotchi's shapes even
    if (sc < 2) sc = 2;
    const int w = (int)(128 * sc), h = (int)(76 * sc);
    s_menu_buf = (uint16_t*)heap_caps_calloc((size_t)w * h, 2, MALLOC_CAP_SPIRAM);
    if (!s_menu_buf) { printf("LoRaFish: no memory for the fish screen\n"); return; }
    s_menu_canvas = lv_canvas_create(s_menu_scr);
    lv_canvas_set_buffer(s_menu_canvas, s_menu_buf, w, h, LV_COLOR_FORMAT_RGB565);
    lv_obj_set_pos(s_menu_canvas, (W - w) / 2, top + ((H - top - h) > 0 && W > H ? (H - top - h) / 2 : 20));
    lv_obj_add_flag(s_menu_canvas, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(s_menu_canvas, LV_OBJ_FLAG_GESTURE_BUBBLE);
    lv_obj_add_event_cb(s_menu_canvas, on_menu_pressed, LV_EVENT_PRESSED, NULL);
    lv_obj_add_event_cb(s_menu_canvas, on_menu_click, LV_EVENT_SHORT_CLICKED, NULL);
    lv_obj_add_event_cb(s_menu_canvas, on_menu_long, LV_EVENT_LONG_PRESSED, NULL);
    lv_obj_add_event_cb(s_menu_canvas, on_menu_gesture, LV_EVENT_GESTURE, NULL);
    lv_obj_add_event_cb(s_menu_canvas, on_menu_canvas_delete, LV_EVENT_DELETE, NULL);

    LoRaFishP4Surface& s = s_menu_surf;
    s.buf = s_menu_buf; s.bw = w; s.bh = h; s.canvas = s_menu_canvas;
    s.ox = 0; s.oy = 0; s.aw = w; s.ah = h;
    s.scale = sc; s.vw = 128; s.vh = 64;
    s.landscape = W > H;
}

static void close_menu_screen() {
    if (!s_menu_scr) return;
    lv_obj_t* scr = s_menu_scr;
    s_menu_scr = NULL;
    s_menu_visible = false;
    lv_obj_delete_async(scr);   // never delete the screen inside its own event
}

extern "C" void lorafish_ui_open_menu(void) {
    lorafish_lock();
    loRaFishOpenMenu();
    lorafish_unlock();
    if (!s_menu_scr) build_menu_screen();
    s_menu_result = LORAFISH_MENU_STAY;
    s_menu_next = 0;
    if (s_menu_scr) lv_screen_load(s_menu_scr);
    ensure_timer();
}

extern "C" bool lorafish_ui_menu_active(void) {
    return s_menu_scr && lv_screen_active() == s_menu_scr;
}

extern "C" bool lorafish_ui_menu_key(uint32_t key) {
    LoRaFishKey k;
    switch (key) {
        case LV_KEY_LEFT:  k = LoRaFishKey::Left;  break;
        case LV_KEY_RIGHT: k = LoRaFishKey::Right; break;
        case LV_KEY_UP:    k = LoRaFishKey::Up;    break;
        case LV_KEY_DOWN:  k = LoRaFishKey::Down;  break;
        case LV_KEY_ENTER: k = LoRaFishKey::Enter; break;
        case LV_KEY_ESC:   k = LoRaFishKey::Back;  break;
        default: return false;
    }
    queue_input(InputType::Key, (int)k, 0);
    return true;
}

// ---- The timer: drawing, navigation, toasts (LVGL task) ------------------------------
static void timer_cb(lv_timer_t* t) {
    (void)t;
    const uint32_t now = now_ms();
    toast_service();

    // Results of fish screen input (worked out on meck_task).
    const int r = s_menu_result;
    if (r != LORAFISH_MENU_STAY) {
        s_menu_result = LORAFISH_MENU_STAY;
        if (lorafish_ui_menu_active()) {
            if (r == LORAFISH_MENU_EXIT) meck_gbc_reopen_menu();
            else meck_ui_show_lorafish_page();
            close_menu_screen();
        }
    }
    // The fish came home from a DX visit while the fish screen showed: the tank.
    if (s_came_home) {
        s_came_home = false;
        if (lorafish_ui_menu_active()) {
            meck_ui_show_lorafish_page();
            close_menu_screen();
        }
    }
    // A fish screen left some other way (a home shortcut, the auto-off): drop it.
    if (s_menu_scr && lv_screen_active() != s_menu_scr) close_menu_screen();

    s_menu_visible = lorafish_ui_menu_active();
    // The tank is drawn only while its page is showing with the screen on;
    // otherwise its PSRAM is given back.
    const bool tank_wanted = s_tank_canvas && meck_ui_lorafish_page_showing() && !meck_screen_is_off();
    if (tank_wanted) s_tank_visible = tank_acquire();
    else {
        s_tank_visible = false;
        if (s_tank_buf) tank_release();
    }

    if (s_tank_visible && s_tank_surf.buf && (int32_t)(now - s_tank_next) >= 0) {
        lorafish_lock();
        const int ms = loRaFishRenderAquarium(&s_tank_surf);
        lorafish_unlock();
        lv_obj_invalidate(s_tank_canvas);
        s_tank_next = now + (uint32_t)ms;
    }
    if (s_menu_visible && s_menu_surf.buf && (s_menu_dirty || (int32_t)(now - s_menu_next) >= 0)) {
        s_menu_dirty = false;
        lorafish_lock();
        const int ms = loRaFishRenderMenu(&s_menu_surf);
        lorafish_unlock();
        lv_obj_invalidate(s_menu_canvas);
        s_menu_next = now + (uint32_t)ms;
    }
}

#endif  // CONFIG_MECK_LORAFISH