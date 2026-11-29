#pragma once

// LoRaGotchi (LoRagotchi-DX, Water edition) for Meck-P4 (CONFIG_MECK_LORAFISH
// builds). The pet engine is LoRaFish.cpp; LoRaFishP4.cpp puts it on screen.
//
// Threads: loRaFishBegin, loRaFishLoop and the input functions run on meck_task
// (they can send DX visit messages); the render functions run on the LVGL task.
// Both sides hold the fish lock (lorafish_lock) while they use the pet.

#include "sdkconfig.h"

#if CONFIG_MECK_LORAFISH

#include <stdint.h>
#include <stddef.h>

namespace mesh { class RTCClock; }
struct LoRaFishP4Surface;

// Results of a gesture or key on the fish screen.
enum {
  LORAFISH_MENU_STAY = 0,   // stay on the fish screen (redraw)
  LORAFISH_MENU_EXIT,       // back to the Games menu
  LORAFISH_MENU_HOME        // to the aquarium home page
};

enum class LoRaFishKey : uint8_t { Left, Right, Up, Down, Enter, Back };

void loRaFishBegin(const char* nodeName, mesh::RTCClock* rtc);
bool loRaFishLoop(bool displayOn, bool aquariumOnScreen, bool menuOnScreen);   // true: fish just came home
void loRaFishFlush();             // save the pet before a power-off

// Mesh events that feed the fish (meck_task; they take the fish lock).
void loRaFishOnMessage();        // a text message arrived
void loRaFishOnContactAdvert();  // an advert from a contact was heard
void loRaFishOnAck();            // a DM this node sent was acknowledged
void loRaFishOnControlData(const uint8_t* payload, int len);   // Range Check replies
bool loRaFishPetSleeping();      // the pet is asleep (Sleep/Wake hours): bedtime quiet

// Draw onto a canvas surface; return milliseconds until the next frame.
int  loRaFishRenderAquarium(LoRaFishP4Surface* s);
int  loRaFishRenderMenu(LoRaFishP4Surface* s);
bool loRaFishTankNeedsSetup();   // egg adoption, new pet or colour setup pending

// Long press on the aquarium page. Returns true when the fish screen should
// open (egg adoption, or the new pet and colour setup).
bool loRaFishAquariumHold();

// Fish screen (opened from the Games menu).
void loRaFishOpenMenu();
int  loRaFishMenuTap(int vx, int vy);   // page virtual coordinates, 128 x 64
int  loRaFishMenuSwipe(int dx, int dy);
int  loRaFishMenuHold();
int  loRaFishMenuKey(LoRaFishKey key);

// Meck Garmin: the watch shows the tank and the fish screen itself (meck_task;
// these take the fish lock). See LoRaFish.cpp for the page format.
void loRaFishSetWatchDriving(bool on);
int  loRaFishWatchInput(uint8_t kind, uint8_t key);
int  loRaFishWatchPage(uint8_t what, uint8_t start, uint8_t* out, int max);

#endif  // CONFIG_MECK_LORAFISH