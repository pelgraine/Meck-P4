#pragma once
// =============================================================================
// LoRaFishP4.h -- puts LoRaGotchi on the Meck-P4 screen (CONFIG_MECK_LORAFISH):
// the aquarium home page, the fish screen under Games > LoRaGotchi, the fish
// lock, and the drawing helpers the pet engine (LoRaFish.cpp) and the
// Aquarium art (LoRaFishAquariumArt.cpp) draw with.
// =============================================================================
#include "sdkconfig.h"

#if CONFIG_MECK_LORAFISH

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

// An RGB565 canvas the pet draws on, and where its virtual page sits on it.
struct LoRaFishP4Surface {
  uint16_t* buf;    // pixels, bw x bh, row by row
  int bw, bh;       // canvas size, pixels
  void* canvas;     // the lv_canvas showing buf (for text drawing)
  int ox, oy;       // top-left of the page area on the canvas, pixels
  int aw, ah;       // page area size, pixels
  float scale;      // panel pixels per virtual pixel
  int vw, vh;       // virtual page size (LoRaGotchi coordinates)
  bool landscape;   // the panel is in landscape
};

#ifdef __cplusplus
extern "C" {
#endif

// The fish lock (recursive): meck_task and the LVGL task both use the pet.
void lorafish_lock(void);
void lorafish_unlock(void);

// Drawing on a surface (pixels on the canvas; clipped).
void lorafish_p4_fill(LoRaFishP4Surface* s, int x, int y, int w, int h, uint16_t rgb565);
void lorafish_p4_text(LoRaFishP4Surface* s, int x, int y, const char* text, uint16_t rgb565, int size);
int  lorafish_p4_text_width(LoRaFishP4Surface* s, const char* text, int size);

// What the engine asks of Meck (LoRaFish.cpp's UITask stand-in).
int      lorafish_host_unread_count(void);
uint16_t lorafish_host_battery_mv(void);
void     lorafish_host_toast(const char* text, int ms);
bool     lorafish_host_toast_showing(void);
// Meck Garmin: copy the pop-up message showing now; false when none is.
bool     lorafish_host_toast_copy(char* out, size_t size);
// Meck Garmin: the watch is showing the tank (tank) or the fish screen (menu).
// Each call holds for 3 seconds; the watch asks again while it shows them.
void     lorafish_watch_showing(bool tank, bool menu);

// ---- MeckUI.cpp hooks (LVGL task) ----
// Build the aquarium on its home page (a tileview tile); called once from the
// home screen builder, and again after an orientation rebuild.
void lorafish_ui_create_page(void* tile);
// The home screen is unloading or being rebuilt: drop the page's objects.
void lorafish_ui_page_destroyed(void);
// The tank page is (or isn't) the page on screen; called on every page change.
void lorafish_ui_set_page_visible(bool visible);
// Open the fish screen (Games > LoRaGotchi). Must run on the LVGL task.
void lorafish_ui_open_menu(void);
// True while the fish screen is the active screen.
bool lorafish_ui_menu_active(void);
// Enter on the aquarium page: opens the fish screen when its prompt is showing (true = handled).
bool lorafish_ui_tank_enter(void);
// A K270 key while the fish screen is active (LV_KEY_* or a character).
// Returns true when it was used.
bool lorafish_ui_menu_key(uint32_t key);

// ---- meck_app.cpp hooks (meck_task) ----
void lorafish_app_begin(const char* node_name, void* rtc_clock);
void lorafish_app_service(void);   // every meck_task loop: pet loop + queued input
void lorafish_app_flush(void);     // before a power-off or restart

// Bedtime quiet (LoRagotchi-DX v1.2.0): while the pet sleeps, message tones stay
// silent; a DM from a favourite still gets its tone.
void lorafish_note_dm(bool sender_is_favourite);   // meck_task, each received DM
bool lorafish_dm_tone_allowed(void);    // LVGL task: consumes the DM permission
bool lorafish_channel_tone_allowed(void);           // LVGL task

#ifdef __cplusplus
}
#endif

#endif  // CONFIG_MECK_LORAFISH