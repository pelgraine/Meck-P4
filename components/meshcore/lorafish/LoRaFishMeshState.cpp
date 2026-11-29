// =============================================================================
// LoRaFishMeshState.cpp -- LoRaGotchi DX visit state for the Meck-P4
// LoRaGotchi build (CONFIG_MECK_LORAFISH). Ported from Meck Watch's fish build
// (MyMesh.cpp there), which took it from LoRagotchi-DX's MyMesh.cpp (MIT, see
// lorafish/NOTICE.md). Meck Watch used Arduino Preferences in namespace
// "lfgdx"; this uses ESP-IDF NVS directly with the same namespace and keys.
// =============================================================================
#include "sdkconfig.h"

#if CONFIG_MECK_LORAFISH

#include <stdio.h>
#include <string.h>
#include "nvs.h"
#include <new>
#include "esp_heap_caps.h"
#include "LoRaFishMesh.h"
#include "LoRaFishRfStats.h"
#include "LoRagotchiChannelStatus.h"

LoRagotchiChannel::Result LoRagotchiChannel::startupResult = LoRagotchiChannel::Result::AlreadyJoined;

#ifndef LORAFISH_MONO_PIXEL_TINT_RGB565
#define LORAFISH_MONO_PIXEL_TINT_RGB565 0xFFFF
#endif

LoRaFishCommitFrame loRaFishCommitFrame;
LoRaGotchiDXHomeState loragotchiDXHome;
LoRaGotchiDXGuestState loragotchiDXGuest;
LoRaFishGuestReturn loragotchiDXGuestReturn;
LoRaFishVisit loragotchiDXVisit;
LoRaFishReservation loragotchiDXReservation;
LoRaFishArrival loRaFishArrival;
bool loragotchiDXAirFallback = false;
bool loragotchiDXLocalColorCapable = false;
bool loragotchiDXLocalHasColorGenes = false;
uint8_t loragotchiDXLocalColorIndex = 0;
uint8_t loragotchiDXLocalScalesColorIndex = 0;
uint8_t loragotchiDXLocalEyesColorIndex = 0;
uint8_t loragotchiDXLocalMonoPanel = 0;
uint16_t loragotchiDXLocalSpecies = LoRaFishSpecies::TropicalFish;
uint16_t loragotchiDXLocalMonoPixelTint = LORAFISH_MONO_PIXEL_TINT_RGB565;
bool loragotchiDXReturnedFromMonochrome = false;

float lorafish_last_rssi = -127.0f;
float lorafish_last_snr = 0.0f;
unsigned long lorafish_last_rf_ms = 0;
uint32_t lorafish_rf_sample_seq = 0;

LoRaFishRfStats::Window* lorafish_rf_stats = nullptr;
void lorafish_rf_stats_record(uint32_t now, const uint8_t* raw, int len) {
    if (!lorafish_rf_stats) {
        void* mem = heap_caps_malloc(sizeof(LoRaFishRfStats::Window), MALLOC_CAP_SPIRAM);
        if (!mem) return;
        lorafish_rf_stats = new (mem) LoRaFishRfStats::Window();
    }
    lorafish_rf_stats->record(now, raw, len);
}

static constexpr uint32_t LORAFISH_DX_STATE_MAGIC = 0x4C464732UL; // "LFG2"
static constexpr uint16_t LORAFISH_DX_STATE_VERSION = 4;

void loragotchiDXSave() {
  nvs_handle_t h;
  if (nvs_open("lfgdx", NVS_READWRITE, &h) != ESP_OK) return;
  nvs_set_u32(h, "magic", LORAFISH_DX_STATE_MAGIC);
  nvs_set_u16(h, "ver", LORAFISH_DX_STATE_VERSION);
  nvs_set_blob(h, "home", &loragotchiDXHome, sizeof(loragotchiDXHome));
  nvs_set_blob(h, "guest", &loragotchiDXGuest, sizeof(loragotchiDXGuest));
  nvs_commit(h);
  nvs_close(h);
}

void loragotchiDXLoad() {
  // DX travel is deliberately SESSION-ONLY state.
  // We load the previous home record only to retain the stable fishid, then
  // every boot repatriates the local fish and empties the guest slot.
  uint32_t savedFishId = 0;
  nvs_handle_t h;
  if (nvs_open("lfgdx", NVS_READONLY, &h) == ESP_OK) {
    LoRaGotchiDXHomeState savedHome{};
    size_t storedSize = 0;
    if (nvs_get_blob(h, "home", nullptr, &storedSize) == ESP_OK &&
        (storedSize == offsetof(LoRaGotchiDXHomeState, destinationKey) ||
         storedSize == sizeof(savedHome))) {
      if (nvs_get_blob(h, "home", &savedHome, &storedSize) == ESP_OK)
        savedFishId = savedHome.fishid;
    }
    nvs_close(h);
  }

  loragotchiDXHome = LoRaGotchiDXHomeState{};
  loragotchiDXHome.fishid = savedFishId;
  loragotchiDXGuest = LoRaGotchiDXGuestState{};
  loragotchiDXGuestReturn = LoRaFishGuestReturn{};
  loRaFishArrival = LoRaFishArrival{};
  loragotchiDXVisit = LoRaFishVisit{};
  loragotchiDXReservation = LoRaFishReservation{};
  loragotchiDXReturnedFromMonochrome = false;

  printf("[LFG1 PEER] BOOT: DX session cleared; local fish HOME; guest slot EMPTY\n");

  // Persist the clean baseline. This also upgrades older layouts to the
  // current magic/version without ever restoring stale travel state.
  loragotchiDXSave();
}

#endif  // CONFIG_MECK_LORAFISH
