#pragma once
// =============================================================================
// LoRaFishMesh.h -- LoRaGotchi DX visit state shared by the pet engine
// (LoRaFish.cpp) and the mesh (MeckMesh.h), for the Meck-P4 LoRaGotchi build
// (CONFIG_MECK_LORAFISH). Taken from Meck Watch's fish build (MyMesh.h there),
// which took it from LoRagotchi-DX's MyMesh.h (MIT, see lorafish/NOTICE.md).
// =============================================================================
#include "sdkconfig.h"

#if CONFIG_MECK_LORAFISH

#include <stdint.h>
#include <stddef.h>

#ifndef LORAGOTCHI_WATER_EDITION
#define LORAGOTCHI_WATER_EDITION 1
#endif

#include "LoRaFishGuestReturn.h"
#include "LoRaFishVisit.h"
#include "LoRaFishSpecies.h"
#include "LoRaFishArrival.h"
#include "LoRaFishCommit.h"
#include "LoRaFishRfStats.h"
extern LoRaFishRfStats::Window* lorafish_rf_stats;

extern float lorafish_last_rssi;
extern float lorafish_last_snr;
extern unsigned long lorafish_last_rf_ms;
extern uint32_t lorafish_rf_sample_seq;
// RF Monitor+ packet counts (LoRagotchi-DX v1.2.0), used here only for the pet's
// "mesh weather" sparkle. In PSRAM (nullptr until the first packet); fed from
// logRxRaw on meck_task and read by the tank drawing, both under the fish lock.
void lorafish_rf_stats_record(uint32_t now, const uint8_t* raw, int len);

struct LoRaGotchiDXHomeState {
  bool pending=false, committing=false, away=false, returned=false;
  uint32_t txid=0, fishid=0, destinationIndex=0;
  char destinationName[32]="";
  uint8_t destinationKey[32]={}; bool destinationKnown=false;
  bool completedVisit=false;  // Consumed once by the care loop, even on a very short visit.
  bool communityVisit=false;
};

// Independent visitor slot. A node can have its own fish away while hosting one guest.
struct LoRaGotchiDXGuestState {
  bool reserved=false, present=false;
  uint8_t ownerKey[32]={}; bool ownerKnown=false;
  uint32_t txid=0, fishid=0;
  uint16_t species=LoRaFishSpecies::TropicalFish;
  uint8_t stage=2;
  uint8_t color=0;
  uint8_t scalesColor=0;
  uint8_t eyesColor=0;
  uint16_t monoPixelTint=0xFFFF;
  uint8_t monoPanel=0; // 0 Blue, 1 White, 2 Yellow/Blue; supplied by P1 extension.
  bool colorCapable=false;
  char guestName[24]="DX Fish";
  char homeName[32]="";
};

extern LoRaGotchiDXHomeState loragotchiDXHome;
extern LoRaGotchiDXGuestState loragotchiDXGuest;
extern LoRaFishGuestReturn loragotchiDXGuestReturn;
extern LoRaFishVisit loragotchiDXVisit;
extern LoRaFishReservation loragotchiDXReservation;
extern bool loragotchiDXAirFallback; // session-only presentation warning; never persisted
extern bool loragotchiDXLocalColorCapable;
extern bool loragotchiDXLocalHasColorGenes;
extern uint8_t loragotchiDXLocalColorIndex;
extern uint8_t loragotchiDXLocalScalesColorIndex;
extern uint8_t loragotchiDXLocalEyesColorIndex;
extern uint8_t loragotchiDXLocalMonoPanel;
extern uint16_t loragotchiDXLocalSpecies;
extern uint16_t loragotchiDXLocalMonoPixelTint;
extern bool loragotchiDXReturnedFromMonochrome;
bool loragotchiEggMessage(const uint8_t* key, const char* text, char* reply, size_t size);
void loragotchiDXLoad();
void loragotchiDXSave();

// The arrival confirmation job and the frozen COMMIT frame (file-static in
// Meck Watch's MyMesh.cpp; shared here because MeckMesh.h is a header).
extern LoRaFishArrival loRaFishArrival;
extern LoRaFishCommitFrame loRaFishCommitFrame;

#endif  // CONFIG_MECK_LORAFISH
