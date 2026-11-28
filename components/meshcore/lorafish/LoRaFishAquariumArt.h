#pragma once
// =============================================================================
// LoRaFishAquariumArt.h -- the LoRaGotchi tank and animals on Meck-P4, drawn
// as a 2D side view of DrToxic's LoRagotchi-Aquarium art (MIT; see
// lorafish/NOTICE.md). Shapes, sizes, colours and movement come from the
// Aquarium's tank/art.py, water_art.py, anglerfish.py and reef_art.py
// ("Tidal Garden"); the drawing code here is Meck-P4's own.
// =============================================================================
#include "sdkconfig.h"

#if CONFIG_MECK_LORAFISH

#include <stdint.h>
#include "LoRaFishP4.h"

namespace LoRaFishAquariumArt {

// Virtual (LoRaGotchi) pixels per Aquarium model unit. An adult Anglerfish is
// about 2.3 units nose to tail; at this size it comes out about 15% longer
// than the watch's 32-pixel adult sprite would be at the same scale.
static constexpr float kVirtualPerUnit = 15.8f;

struct Creature {
  uint16_t species = 0;   // LoRaGotchi Water ID 0..14 (0 = the original fish)
  uint8_t stage = 2;      // 0 fry, 1 young, 2 adult, 3 elder
  bool right = true;      // facing right
  uint16_t body = 0xFFFF, fins = 0xFFFF, eyes = 0x0000;   // RGB565, already tinted
  float unitPx = 70.0f;   // panel pixels per model unit at adult size
  uint32_t timeMs = 0;    // animation clock
};

// The tank scenery (water, light, reef, sand, seagrass, bubbles) over the
// surface's page area. The still parts are built once per size and copied.
void drawScene(LoRaFishP4Surface* s, uint32_t nowMs);

// One animal centred at (cx, cy), in panel pixels on the surface.
void drawCreature(LoRaFishP4Surface* s, int cx, int cy, const Creature& c);

// One bubble of radius r pixels centred at (cx, cy).
void drawBubble(LoRaFishP4Surface* s, int cx, int cy, float r);

// Darken a rectangle to `keep` of its brightness (under the setup prompt on
// the tank, and the strip behind the status line).
void dim(LoRaFishP4Surface* s, int x, int y, int w, int h, float keep = .35f);

// Free the cached scenery (the page went away).
void releaseScene();

}  // namespace LoRaFishAquariumArt

#endif  // CONFIG_MECK_LORAFISH
