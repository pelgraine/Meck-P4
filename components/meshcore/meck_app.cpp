/*
 * meck_app.cpp — Meck mesh stack lifecycle for T-Display P4
 *
 * Holds the_mesh (Meck instance), the data store, the prefs struct, and
 * the FreeRTOS task that drives the protocol loop. Equivalent to the
 * `static P4Mesh* the_mesh` + `mesh_task` block from the old repo's
 * meshcore_test.cpp, encapsulated here in the meshcore component so
 * main.cpp doesn't need to know any of these types.
 *
 * Public API (in meck.h):
 *   meck_app_init()  — NVS init, identity, channels, contacts
 *   meck_app_start() — spawn meck_task
 *
 * Internal accessor (target.h):
 *   meck_get_instance() — UI code uses this later to read messages,
 *                         contacts, recent heard, etc.
 */

#include "meck.h"
#include "target.h"
#include "MeckMesh.h"
#include "MeckDataStore.h"
#include "MeckImport.h"
#include "MeckExport.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <cstdio>

// Debug Logs: rewrites printf -> meck_debug_log_printf so calls below
// land in the SD log file when Settings > Debug Logs > Start is active.
// See meck_log.h for the macro mechanism.
#include "meck_log.h"
#include "BundledSounds.h"
// #include "BundledPictures.h"  // disabled for v0.3.8
#include "NotifSounds.h"
#include "SerialC6BLEInterface.h"
#include "SerialNimBLEInterface.h"   // BLE companion (ESP-Hosted C6 build only)
#include "MeckCompanion.h"
#include "esp_random.h"
#include "esp_attr.h"     // RTC_NOINIT_ATTR
#include "esp_system.h"   // esp_reset_reason()
#if CONFIG_MECK_LORAFISH
#include "LoRaFishP4.h"   // LoRaGotchi build: the pet's start-up and loop
#endif

// ---- Static instances ----
static P4DataStore g_dataStore;
static P4NodePrefs g_node_prefs;
static P4RNG g_rng;
static P4RTCClock g_rtc;

// Last known clock time for P4RTCClock (MeckMesh.h), kept in RTC no-init
// memory so it survives a reset other than power-on (MeshCore PR #1896).
RTC_NOINIT_ATTR uint32_t g_rtc_backup_time;
RTC_NOINIT_ATTR uint32_t g_rtc_backup_magic;

// After a software restart, crash or watchdog reset, carry on from the last
// saved clock time instead of falling back to the build time. Not on a
// power-on (no-init memory is not valid then, and a time saved before a
// power-off would be stale), and only if the saved time is later than this
// firmware's build time.
static void meck_rtc_restore_after_reset() {
    esp_reset_reason_t reason = esp_reset_reason();
    if (reason == ESP_RST_POWERON || reason == ESP_RST_DEEPSLEEP) return;
    if (g_rtc_backup_magic != P4_RTC_BACKUP_MAGIC) return;
    if (g_rtc_backup_time <= P4RTCClock::compileTimeEpoch()) return;
    g_rtc.setCurrentTime(g_rtc_backup_time);
}
// P4MeshTables replaces upstream SimpleMeshTables so that flood-relayed
// copies of our own outgoing packets aren't filtered before reaching
// onChannelMessageRecv. Without this swap the upstream Mesh.cpp pre-
// marks every outgoing packet in the seen-table at sendFlood time, which
// silently drops every repeater echo of our own send and prevents
// heard_count from ever advancing past zero. See P4MeshTables in
// MeckMesh.h for the full rationale.
static P4MeshTables g_mesh_tables;
static Meck* g_the_mesh = nullptr;
NotifSounds g_notif_sounds;

// ---- C6 AT pointer (shared by BLE and WiFi) ----
static Cpp_Bus_Driver::Esp_At* g_c6_at = nullptr;

#if MECK_BLE_ENABLED
// ---- BLE companion transport: NimBLE on the P4, C6 as radio via ESP-Hosted ----
static SerialNimBLEInterface g_ble_interface;
static MeckCompanion g_companion;
#endif

// ---- WiFi companion transport via ESP32-C6 AT over SDIO ----
#include "SerialC6WiFiInterface.h"
#include "MeckWebFetch.h"
#include "esp_heap_caps.h"           // PSRAM alloc for the web reader buffers
static SerialC6WiFiInterface g_wifi_interface;
static MeckCompanion g_wifi_companion;

// ---- External BLE keyboard host via ESP32-C6 BLE central ----
// Repurposed SerialC6BLEInterface.h now declares C6BleKeyboard. Wired in
// unconditionally (independent of the compiled-out MECK_BLE_ENABLED companion).
static C6BleKeyboard g_blekbd;

// Deferred control (UI task -> meck_task; all C6/SDIO ops run on meck_task).
static volatile int  g_kbd_pending_action  = 0;   // +1 enable, -1 disable
static volatile int  g_kbd_pending_browse  = 0;   // +1 start, -1 stop
static volatile bool g_kbd_pending_connect = false;
static char          g_kbd_pending_addr[18] = {0};

#if MECK_BLE_ENABLED
// Deferred BLE enable/disable
static volatile int g_ble_pending_action = 0;
// Set by meck_ble_boot_start(): true once the ESP-Hosted link to the C6 is up.
static volatile bool g_ble_link_up = false;
#endif

extern "C" void meck_ble_bind(void* esp_at_ptr) {
    g_c6_at = (Cpp_Bus_Driver::Esp_At*)esp_at_ptr;
    printf("meck_ble_bind: C6 AT pointer bound\n");
}

// ---- Battery gauge ----
static meck_battery_fn g_battery_get_mv  = nullptr;
static meck_battery_fn g_battery_get_pct = nullptr;

extern "C" void meck_battery_bind(meck_battery_fn get_mv, meck_battery_fn get_pct) {
    g_battery_get_mv  = get_mv;
    g_battery_get_pct = get_pct;
    printf("meck_battery_bind: gauge bound\n");
}

extern "C" uint16_t meck_battery_get_mv() {
    return g_battery_get_mv ? g_battery_get_mv() : 0;
}

extern "C" uint16_t meck_battery_get_pct() {
    return g_battery_get_pct ? g_battery_get_pct() : 0;
}

// ---- Companion push wrappers (forward to active companions) ----

extern "C" void meck_companion_push_channel_msg(uint8_t ch_idx, uint8_t path_len,
                                                  uint32_t timestamp, int8_t snr_x4,
                                                  uint8_t scope_marker,
                                                  const uint8_t* path, uint8_t path_bytes,
                                                  const char* text) {
#if MECK_BLE_ENABLED
    g_companion.pushChannelMessage(ch_idx, path_len, timestamp, snr_x4,
                                   scope_marker, path, path_bytes, text);
#endif
    g_wifi_companion.pushChannelMessage(ch_idx, path_len, timestamp, snr_x4,
                                        scope_marker, path, path_bytes, text);
}

extern "C" void meck_companion_push_contact_msg(const uint8_t* pub_key_prefix,
                                                  uint8_t path_len, uint8_t txt_type,
                                                  uint32_t timestamp, int8_t snr_x4,
                                                  const uint8_t* extra, int extra_len,
                                                  const char* text) {
#if MECK_BLE_ENABLED
    g_companion.pushContactMessage(pub_key_prefix, path_len, txt_type, timestamp, snr_x4, extra, extra_len, text);
#endif
    g_wifi_companion.pushContactMessage(pub_key_prefix, path_len, txt_type, timestamp, snr_x4, extra, extra_len, text);
}

extern "C" void meck_companion_push_send_confirmed(const uint8_t* ack_hash, uint32_t trip_time) {
#if MECK_BLE_ENABLED
    g_companion.pushSendConfirmed(ack_hash, trip_time);
#endif
    g_wifi_companion.pushSendConfirmed(ack_hash, trip_time);
}

extern "C" void meck_companion_push_rx_log(int8_t snr_x4, int8_t rssi,
                                            const uint8_t* raw, int len) {
#if MECK_BLE_ENABLED
    g_companion.pushRxLog(snr_x4, rssi, raw, len);
#endif
    g_wifi_companion.pushRxLog(snr_x4, rssi, raw, len);
}

extern "C" void meck_companion_push_new_advert(const void* contact_info) {
    const ContactInfo* ci = (const ContactInfo*)contact_info;
#if MECK_BLE_ENABLED
    g_companion.pushNewAdvert(*ci);
#endif
    g_wifi_companion.pushNewAdvert(*ci);
}

extern "C" void meck_companion_push_advert(const uint8_t* pub_key) {
#if MECK_BLE_ENABLED
    g_companion.pushAdvert(pub_key);
#endif
    g_wifi_companion.pushAdvert(pub_key);
}

extern "C" void meck_companion_push_path_updated(const uint8_t* pub_key) {
#if MECK_BLE_ENABLED
    g_companion.pushPathUpdated(pub_key);
#endif
    g_wifi_companion.pushPathUpdated(pub_key);
}

extern "C" void meck_companion_push_login_success(const uint8_t* pub_key,
                                                   uint32_t server_clock,
                                                   uint8_t is_admin,
                                                   uint8_t acl_permissions,
                                                   uint8_t fw_ver_level) {
#if MECK_BLE_ENABLED
    g_companion.pushLoginSuccess(pub_key, server_clock, is_admin,
                                 acl_permissions, fw_ver_level);
#endif
    g_wifi_companion.pushLoginSuccess(pub_key, server_clock, is_admin,
                                      acl_permissions, fw_ver_level);
}

extern "C" void meck_companion_push_login_fail(const uint8_t* pub_key) {
#if MECK_BLE_ENABLED
    g_companion.pushLoginFail(pub_key);
#endif
    g_wifi_companion.pushLoginFail(pub_key);
}

extern "C" void meck_companion_push_status_response(const uint8_t* pub_key,
                                                     const uint8_t* payload,
                                                     uint8_t payload_len) {
#if MECK_BLE_ENABLED
    g_companion.pushStatusResponse(pub_key, payload, payload_len);
#endif
    g_wifi_companion.pushStatusResponse(pub_key, payload, payload_len);
}

extern "C" void meck_companion_push_cli_reply(const uint8_t* pub_key,
                                               uint8_t path_len,
                                               uint32_t timestamp,
                                               int8_t snr_x4,
                                               const char* text) {
#if MECK_BLE_ENABLED
    g_companion.pushCliReply(pub_key, path_len, timestamp, snr_x4, text);
#endif
    g_wifi_companion.pushCliReply(pub_key, path_len, timestamp, snr_x4, text);
}

extern "C" void meck_companion_push_binary_response(uint32_t tag,
                                                     const uint8_t* payload,
                                                     uint8_t payload_len) {
#if MECK_BLE_ENABLED
    g_companion.pushBinaryResponse(tag, payload, payload_len);
#endif
    g_wifi_companion.pushBinaryResponse(tag, payload, payload_len);
}

extern "C" void meck_companion_push_control_data(int8_t snr_x4, int8_t rssi, uint8_t path_len,
                                                  const uint8_t* payload, int payload_len) {
#if MECK_BLE_ENABLED
    g_companion.pushControlData(snr_x4, rssi, path_len, payload, payload_len);
#endif
    g_wifi_companion.pushControlData(snr_x4, rssi, path_len, payload, payload_len);
}

extern "C" void meck_companion_push_trace_data(uint8_t path_len, uint8_t flags,
                                                uint32_t tag, uint32_t auth_code,
                                                const uint8_t* path_hashes,
                                                const uint8_t* path_snrs, int8_t final_snr_x4) {
#if MECK_BLE_ENABLED
    g_companion.pushTraceData(path_len, flags, tag, auth_code, path_hashes, path_snrs, final_snr_x4);
#endif
    g_wifi_companion.pushTraceData(path_len, flags, tag, auth_code, path_hashes, path_snrs, final_snr_x4);
}

extern "C" void meck_companion_push_path_discovery(const uint8_t* pub_key,
                                                    const uint8_t* out_path, uint8_t out_path_len,
                                                    const uint8_t* in_path, uint8_t in_path_len) {
#if MECK_BLE_ENABLED
    g_companion.pushPathDiscovery(pub_key, out_path, out_path_len, in_path, in_path_len);
#endif
    g_wifi_companion.pushPathDiscovery(pub_key, out_path, out_path_len, in_path, in_path_len);
}

extern "C" void meck_companion_push_telemetry_response(const uint8_t* pub_key,
                                                        const uint8_t* payload,
                                                        uint8_t payload_len) {
#if MECK_BLE_ENABLED
    g_companion.pushTelemetryResponse(pub_key, payload, payload_len);
#endif
    g_wifi_companion.pushTelemetryResponse(pub_key, payload, payload_len);
}

extern "C" void meck_companion_push_raw_data(int8_t snr_x4, int8_t rssi,
                                              const uint8_t* payload, int payload_len) {
#if MECK_BLE_ENABLED
    g_companion.pushRawData(snr_x4, rssi, payload, payload_len);
#endif
    g_wifi_companion.pushRawData(snr_x4, rssi, payload, payload_len);
}

extern "C" void meck_companion_push_channel_data(int8_t snr_x4, uint8_t ch_idx, uint8_t path_len,
                                                  uint16_t data_type, const uint8_t* data,
                                                  int data_len) {
#if MECK_BLE_ENABLED
    g_companion.pushChannelData(snr_x4, ch_idx, path_len, data_type, data, data_len);
#endif
    g_wifi_companion.pushChannelData(snr_x4, ch_idx, path_len, data_type, data, data_len);
}

extern "C" void meck_companion_push_contact_deleted(const uint8_t* pub_key) {
#if MECK_BLE_ENABLED
    g_companion.pushContactDeleted(pub_key);
#endif
    g_wifi_companion.pushContactDeleted(pub_key);
}

extern "C" void meck_companion_push_contacts_full(void) {
#if MECK_BLE_ENABLED
    g_companion.pushContactsFull();
#endif
    g_wifi_companion.pushContactsFull();
}

#if CONFIG_MECK_LORAFISH
// LoRaGotchi build: true while a companion app is connected (BLE or WiFi).
extern "C" bool meck_lorafish_app_connected() {
#if MECK_BLE_ENABLED
    if (g_companion.appConnected()) return true;
#endif
    return g_wifi_companion.appConnected();
}
#endif

#if MECK_BLE_ENABLED
extern "C" void meck_ble_set_enabled(bool enabled) {
    g_ble_pending_action = enabled ? 1 : -1;
    printf("meck_ble_set_enabled: queued %s\n", enabled ? "ON" : "OFF");
}

extern "C" bool meck_ble_is_enabled() {
    return g_ble_interface.isEnabled();
}

extern "C" void meck_ble_boot_start(bool c6_link_up) {
    g_ble_link_up = c6_link_up;
    if (!c6_link_up) {
        printf("meck_ble_boot_start: ESP-Hosted link to the C6 is down, BLE companion unavailable\n");
        return;
    }
    if (g_node_prefs.ble_enabled != 0) {
        g_ble_pending_action = 1;
        printf("meck_ble_boot_start: BLE companion on in Settings, starting\n");
    } else {
        printf("meck_ble_boot_start: BLE companion off in Settings\n");
    }
}

// Called by the BLE companion (meck_task) when the connected, paired app,
// phone or watch, has collected every waiting message. Every message the
// P4 counts as unread was queued for the app when it arrived, so all of it
// has now reached the app: mark it read on the P4. Channels here (their
// unread counts are kept on this task); DMs through the UI task, which owns
// the DM rings and marks them read once its rings hold nothing newer.
// With no app connected nothing calls this, so messages stay unread.
static void meck_ble_app_synced() {
    if (!g_the_mesh) return;
    int ch_unread = g_the_mesh->getUnreadCount();
    if (ch_unread > 0) {
        g_the_mesh->clearUnread();
        printf("BLE companion: app has every message, %d channel message(s) marked read\n",
               ch_unread);
    }
    meck_ui_mark_dms_read_upto(g_the_mesh->getDMSeqIn());
}

// Process deferred BLE enable/disable — called from meck_task only.
static void meck_apply_pending_ble() {
    int action = g_ble_pending_action;
    if (action == 0) return;
    g_ble_pending_action = 0;

    if (action > 0 && !g_ble_interface.isEnabled() && !g_ble_link_up) {
        printf("meck_apply_pending_ble: ESP-Hosted link to the C6 is not up, not enabling\n");
    } else if (action > 0 && !g_ble_interface.isEnabled()) {
        // Disable WiFi first (mutual exclusivity — shared SDIO bus)
        if (g_wifi_interface.isEnabled()) {
            g_wifi_interface.disable();
            printf("meck_apply_pending_ble: disabled WiFi (mutual excl)\n");
        }
        g_ble_interface.setPin(g_node_prefs.ble_pin);
        g_ble_interface.enable();
        printf("meck_apply_pending_ble: %s\n",
               g_ble_interface.isEnabled() ? "enabled" : "enable FAILED");
    } else if (action < 0 && g_ble_interface.isEnabled()) {
        g_ble_interface.disable();
        printf("meck_apply_pending_ble: disabled\n");
    }
}
#endif

// ---- Deferred WiFi enable/disable (same SDIO contention pattern) ----
static volatile int g_wifi_pending_action = 0;

extern "C" void meck_wifi_set_enabled(bool enabled) {
    g_wifi_pending_action = enabled ? 1 : -1;
    printf("meck_wifi_set_enabled: queued %s\n", enabled ? "ON" : "OFF");
}

extern "C" bool meck_wifi_is_enabled() {
    return g_wifi_interface.isEnabled();
}

extern "C" bool meck_wifi_is_connected() {
    return g_wifi_interface.isWiFiConnected();
}

extern "C" const char* meck_wifi_get_ip() {
    return g_wifi_interface.getIP();
}

// ---- C6 SDIO link-wedge recovery ----
// Bulk companion traffic (contact import/delete storms) can wedge the C6's
// SDIO TX path: get_tx_block_buffer_length times out, RX keeps working, and
// every later AT command dies the same way -- including disable/enable,
// which is why toggling WiFi could not recover and only a reboot did. The
// reboot works because boot pulses the C6 enable line (XL9535_ESP32C6_EN)
// through Esp_At's reset callback; Esp_At::begin() performs that same pulse
// plus full SDIO + AT re-init. This pass does it in place: tear down
// interface state with no AT traffic, reboot the C6, re-enable with stored
// credentials. Budget of 3 attempts; any user toggle re-arms it (the
// counter reset in meck_apply_pending_wifi below).
static uint8_t g_wifi_recover_attempts = 0;

static void meck_wifi_check_recovery() {
    if (!g_wifi_interface.isLinkWedged()) return;
    if (!g_c6_at) return;

    if (g_wifi_recover_attempts >= 3) {
        printf("WiFi recovery: giving up after 3 C6 resets; toggle WiFi in Settings to retry\n");
        g_wifi_interface.forceDown();
        return;
    }
    g_wifi_recover_attempts++;
    printf("WiFi recovery: C6 SDIO link wedged -- resetting C6 (attempt %u/3)\n",
           (unsigned)g_wifi_recover_attempts);

#if MECK_BLE_KEYBOARD_ENABLED
    // The BLE keyboard shares the AT link; a C6 reboot forgets its state.
    // Follow the webfetch precedent: leave it off and tell the user.
    const bool kbd_was_enabled = g_blekbd.isEnabled();
#endif

    g_wifi_interface.forceDown();

    if (g_c6_at->begin() == false) {
        printf("WiFi recovery: C6 reset/begin FAILED\n");
        return;
    }

#if MECK_BLE_KEYBOARD_ENABLED
    if (kbd_was_enabled) {
        g_blekbd.disable();
        printf("WiFi recovery: BLE keyboard was reset with the C6 -- re-enable it in Settings\n");
    }
#endif

    g_wifi_interface.begin(g_c6_at);
    g_wifi_interface.setCredentials(g_node_prefs.wifi_ssid, g_node_prefs.wifi_password);
    g_wifi_interface.enable();
    if (g_wifi_interface.isEnabled()) {
        printf("WiFi recovery: recovered (IP: %s)\n", g_wifi_interface.getIP());
        g_wifi_recover_attempts = 0;
    } else {
        printf("WiFi recovery: enable failed after C6 reset\n");
    }
}

static void meck_apply_pending_wifi() {
    int action = g_wifi_pending_action;
    if (action == 0) return;
    g_wifi_pending_action = 0;

    // Any user action grants a fresh recovery budget.
    g_wifi_recover_attempts = 0;

    if (action > 0 && !g_wifi_interface.isEnabled() && g_c6_at) {
#if MECK_BLE_ENABLED
        // Disable BLE first (mutual exclusivity — shared SDIO bus)
        if (g_ble_interface.isEnabled()) {
            g_ble_interface.disable();
            printf("meck_apply_pending_wifi: disabled BLE (mutual excl)\n");
        }
#endif
        g_wifi_interface.begin(g_c6_at);
        g_wifi_interface.setCredentials(g_node_prefs.wifi_ssid, g_node_prefs.wifi_password);
        g_wifi_interface.enable();
        if (g_wifi_interface.isEnabled()) {
            printf("meck_apply_pending_wifi: enabled (IP: %s)\n", g_wifi_interface.getIP());
        } else {
            printf("meck_apply_pending_wifi: enable FAILED\n");
        }
    } else if (action < 0 && g_wifi_interface.isEnabled()) {
        g_wifi_interface.disable();
        printf("meck_apply_pending_wifi: disabled\n");
    }
}

// ---- Web reader: cross-task fetch + parsed result (Stage 3) ----
// The UI (LVGL task) posts a fetch request via meck_web_request(); the
// SDIO-touching work runs here on meck_task. We switch off any active
// companion to free the C6, drive a plain-http GET + reader-mode parse via
// MeckWebFetch into shared PSRAM buffers, and expose the result to the UI
// through the meck_web_* getters. The UI polls meck_web_result_ready() on an
// LVGL timer. Everything is left off afterwards (re-enable a companion
// manually).

// Shared browser buffers (PSRAM, allocated on first request). The response is
// capped at WEBFETCH_RESP_CAP, so extracted text cannot exceed it.
#define MECK_WEB_TEXT_CAP   16384
#define MECK_WEB_MAX_LINKS  64
#define MECK_WEB_MAX_FORMS  4

static char     g_web_req_url[256]   = {0};
static char*    g_web_text           = nullptr;
static WebLink* g_web_links          = nullptr;
static WebForm* g_web_forms          = nullptr;
static volatile bool g_web_req_pending  = false;  // UI -> meck_task
static volatile bool g_web_result_ready = false;  // meck_task -> UI
static volatile bool g_web_busy         = false;  // fetch in flight
static volatile bool g_web_ok           = false;  // last fetch succeeded
static int g_web_text_len   = 0;
static int g_web_link_count = 0;
static int g_web_form_count = 0;
static volatile bool g_web_truncated = false;  // last fetch hit the byte cap (too large)

extern "C" void meck_web_request(const char* url) {
    if (!url) return;
    strncpy(g_web_req_url, url, sizeof(g_web_req_url) - 1);
    g_web_req_url[sizeof(g_web_req_url) - 1] = '\0';
    g_web_result_ready = false;
    g_web_req_pending = true;
    printf("meck_web_request: queued %s\n", g_web_req_url);
}

// Back-compat trigger (Settings > WiFi "Fetch test page"): request example.com.
extern "C" void meck_web_fetch_test() {
    meck_web_request("http://example.com");
}

extern "C" bool meck_web_busy(void)         { return g_web_busy; }
extern "C" bool meck_web_result_ready(void) { return g_web_result_ready; }
extern "C" bool meck_web_ok(void)           { return g_web_ok; }
extern "C" bool meck_web_truncated(void)    { return g_web_truncated; }
extern "C" int  meck_web_link_count(void)   { return g_web_link_count; }
extern "C" const char* meck_web_text(void)  { return g_web_text ? g_web_text : ""; }
extern "C" const char* meck_web_link_url(int i) {
    if (!g_web_links || i < 0 || i >= g_web_link_count) return "";
    return g_web_links[i].url;
}
extern "C" const char* meck_web_link_text(int i) {
    if (!g_web_links || i < 0 || i >= g_web_link_count) return "";
    return g_web_links[i].text;
}
extern "C" int meck_web_form_count(void) { return g_web_form_count; }
extern "C" const char* meck_web_form_action(int f) {
    if (!g_web_forms || f < 0 || f >= g_web_form_count) return "";
    return g_web_forms[f].action;
}
extern "C" bool meck_web_form_is_post(int f) {
    if (!g_web_forms || f < 0 || f >= g_web_form_count) return false;
    return g_web_forms[f].isPost;
}
extern "C" int meck_web_form_field_count(int f) {
    if (!g_web_forms || f < 0 || f >= g_web_form_count) return 0;
    return g_web_forms[f].fieldCount;
}
extern "C" const char* meck_web_form_field_name(int f, int i) {
    if (!g_web_forms || f < 0 || f >= g_web_form_count) return "";
    if (i < 0 || i >= g_web_forms[f].fieldCount) return "";
    return g_web_forms[f].fields[i].name;
}
extern "C" const char* meck_web_form_field_label(int f, int i) {
    if (!g_web_forms || f < 0 || f >= g_web_form_count) return "";
    if (i < 0 || i >= g_web_forms[f].fieldCount) return "";
    return g_web_forms[f].fields[i].label;
}
extern "C" const char* meck_web_form_field_value(int f, int i) {
    if (!g_web_forms || f < 0 || f >= g_web_form_count) return "";
    if (i < 0 || i >= g_web_forms[f].fieldCount) return "";
    return g_web_forms[f].fields[i].value;
}
extern "C" char meck_web_form_field_type(int f, int i) {
    if (!g_web_forms || f < 0 || f >= g_web_form_count) return 0;
    if (i < 0 || i >= g_web_forms[f].fieldCount) return 0;
    return g_web_forms[f].fields[i].type;
}

// Percent-encode `in` into `out` using form/query rules: unreserved chars are
// kept, space becomes '+', everything else becomes %XX. Always NUL-terminates;
// stops early rather than overflowing `out`. Returns chars written (sans NUL).
static int web_url_encode(const char* in, char* out, int out_cap) {
    static const char* hex = "0123456789ABCDEF";
    int n = 0;
    for (const unsigned char* p = (const unsigned char*)in; *p; p++) {
        unsigned char c = *p;
        bool unreserved = (c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
                          (c >= '0' && c <= '9') ||
                          c == '-' || c == '_' || c == '.' || c == '~';
        if (unreserved) {
            if (n + 1 >= out_cap) break;
            out[n++] = (char)c;
        } else if (c == ' ') {
            if (n + 1 >= out_cap) break;
            out[n++] = '+';
        } else {
            if (n + 3 >= out_cap) break;
            out[n++] = '%';
            out[n++] = hex[c >> 4];
            out[n++] = hex[c & 0x0F];
        }
    }
    out[n] = '\0';
    return n;
}

// Set the current value of field i in form f (used by the fill UI before
// submit). Bounded to WEB_MAX_FIELD_VALUE.
extern "C" void meck_web_form_set_field_value(int f, int i, const char* v) {
    if (!g_web_forms || f < 0 || f >= g_web_form_count) return;
    if (i < 0 || i >= g_web_forms[f].fieldCount) return;
    if (!v) v = "";
    strncpy(g_web_forms[f].fields[i].value, v, WEB_MAX_FIELD_VALUE - 1);
    g_web_forms[f].fields[i].value[WEB_MAX_FIELD_VALUE - 1] = '\0';
}

// Build form f's GET submission URL (action?name=value&...) into `out`.
// Submit ('s') and checkbox ('c') fields are skipped; text/password/hidden
// fields are URL-encoded and included with their current values. Returns the
// URL length written (0 if f is out of range). The caller navigates to it, so
// the reader's history/status stay correct.
extern "C" int meck_web_form_build_get_url(int f, char* out, int out_cap) {
    if (!out || out_cap <= 0) return 0;
    out[0] = '\0';
    if (!g_web_forms || f < 0 || f >= g_web_form_count) return 0;
    const WebForm& form = g_web_forms[f];

    int n = snprintf(out, out_cap, "%s", form.action);
    if (n < 0) { out[0] = '\0'; return 0; }
    if (n >= out_cap) n = out_cap - 1;

    bool first = (strchr(out, '?') == nullptr);
    for (int i = 0; i < form.fieldCount; i++) {
        char t = form.fields[i].type;
        if (t == 's' || t == 'c') continue;          // skip submit buttons / checkboxes
        if (form.fields[i].name[0] == '\0') continue;

        char enc_name[3 * 64 + 1];
        char enc_val[3 * WEB_MAX_FIELD_VALUE + 1];
        web_url_encode(form.fields[i].name,  enc_name, sizeof(enc_name));
        web_url_encode(form.fields[i].value, enc_val,  sizeof(enc_val));

        int avail = out_cap - n;
        int w = snprintf(out + n, avail, "%c%s=%s",
                         first ? '?' : '&', enc_name, enc_val);
        if (w < 0 || w >= avail) { out[out_cap - 1] = '\0'; n = out_cap - 1; break; }
        n += w;
        first = false;
    }
    return n;
}

extern "C" void meck_web_ack_result(void)   { g_web_result_ready = false; }

static void meck_apply_pending_webfetch() {
    if (!g_web_req_pending) return;
    g_web_req_pending = false;

    if (!g_c6_at) {
        printf("meck_apply_pending_webfetch: no C6 AT pointer\n");
        return;
    }

    // Allocate the shared buffers once (PSRAM).
    if (!g_web_text)  g_web_text  = (char*)heap_caps_malloc(MECK_WEB_TEXT_CAP, MALLOC_CAP_SPIRAM);
    if (!g_web_links) g_web_links = (WebLink*)heap_caps_malloc(sizeof(WebLink) * MECK_WEB_MAX_LINKS, MALLOC_CAP_SPIRAM);
    if (!g_web_forms) g_web_forms = (WebForm*)heap_caps_malloc(sizeof(WebForm) * MECK_WEB_MAX_FORMS, MALLOC_CAP_SPIRAM);
    if (!g_web_text || !g_web_links || !g_web_forms) {
        printf("meck_apply_pending_webfetch: PSRAM alloc failed\n");
        g_web_ok = false;
        g_web_text_len = 0;
        g_web_link_count = 0;
        g_web_form_count = 0;
        g_web_truncated = false;
        g_web_result_ready = true;
        return;
    }

    g_web_busy = true;

    // Free the C6: only one consumer can own the shared SDIO link at a time.
#if MECK_BLE_ENABLED
    if (g_ble_interface.isEnabled()) {
        g_ble_interface.disable();
        printf("meck_apply_pending_webfetch: disabled BLE companion (mutual excl)\n");
    }
#endif
    if (g_wifi_interface.isEnabled()) {
        g_wifi_interface.disable();
        printf("meck_apply_pending_webfetch: disabled WiFi companion (mutual excl)\n");
    }
#if MECK_BLE_KEYBOARD_ENABLED
    if (g_blekbd.isEnabled()) {
        g_blekbd.disable();
        printf("meck_apply_pending_webfetch: disabled BLE keyboard (mutual excl)\n");
    }
#endif

    ParseResult pr = {0, 0, 0, false};
    MeckWebFetch fetcher;
    bool got = fetcher.fetch(g_c6_at,
                             g_node_prefs.wifi_ssid,
                             g_node_prefs.wifi_password,
                             g_web_req_url,
                             g_web_text, MECK_WEB_TEXT_CAP,
                             g_web_links, MECK_WEB_MAX_LINKS,
                             g_web_forms, MECK_WEB_MAX_FORMS,
                             &pr);

    g_web_ok = got;
    g_web_text_len = pr.textLen;
    g_web_link_count = pr.linkCount;
    g_web_form_count = pr.formCount;
    g_web_truncated = pr.truncated;
    g_web_busy = false;
    g_web_result_ready = true;
}

// ---- External BLE keyboard host (declared in target.h) ----
// UI-task entry points queue work; the SDIO-touching ops run on meck_task via
// meck_apply_pending_kbd(). read_key / scan accessors / state are read-only and
// safe to call from the UI task directly.
extern "C" void meck_kbd_set_enabled(bool en) { g_kbd_pending_action = en ? 1 : -1; }
extern "C" bool meck_kbd_is_enabled()   { return g_blekbd.isEnabled(); }
extern "C" bool meck_kbd_is_connected() { return g_blekbd.isConnected(); }
extern "C" int  meck_kbd_state()        { return (int)g_blekbd.state(); }
extern "C" const char* meck_kbd_paired_addr() { return g_blekbd.pairedAddr(); }
extern "C" void meck_kbd_start_browse() { g_kbd_pending_browse = 1; }
extern "C" void meck_kbd_stop_browse()  { g_kbd_pending_browse = -1; }
extern "C" int  meck_kbd_scan_count()   { return g_blekbd.scanCount(); }

extern "C" bool meck_kbd_get_scan(int i, char* addr, char* name, int8_t* rssi) {
    C6BleKeyboard::ScanDev d;
    if (!g_blekbd.getScan(i, &d)) return false;
    if (addr) strcpy(addr, d.addr);
    if (name) strcpy(name, d.name);
    if (rssi) *rssi = d.rssi;
    return true;
}

extern "C" void meck_kbd_connect(const char* addr) {
    if (!addr) return;
    strncpy(g_kbd_pending_addr, addr, sizeof(g_kbd_pending_addr) - 1);
    g_kbd_pending_addr[sizeof(g_kbd_pending_addr) - 1] = '\0';
    g_kbd_pending_connect = true;
}

extern "C" uint32_t meck_kbd_read_key() { return g_blekbd.read_key(); }

#if MECK_BLE_KEYBOARD_ENABLED
static void meck_apply_pending_kbd() {
    if (!g_c6_at) return;

    if (g_kbd_pending_action > 0 && !g_blekbd.isEnabled()) {
        g_kbd_pending_action = 0;
        if (g_wifi_interface.isEnabled()) {            // mutual exclusivity
            g_wifi_interface.disable();
            printf("meck_apply_pending_kbd: disabled WiFi (mutual excl)\n");
        }
        g_blekbd.setTargetAddr(g_node_prefs.kbd_addr); // reconnect saved keyboard
        g_blekbd.enable();
    } else if (g_kbd_pending_action < 0 && g_blekbd.isEnabled()) {
        g_kbd_pending_action = 0;
        g_blekbd.disable();
    } else {
        g_kbd_pending_action = 0;
    }

    if (g_kbd_pending_browse > 0)      { g_kbd_pending_browse = 0; g_blekbd.startBrowse(); }
    else if (g_kbd_pending_browse < 0) { g_kbd_pending_browse = 0; g_blekbd.stopBrowse(); }

    if (g_kbd_pending_connect) {
        g_kbd_pending_connect = false;
        g_blekbd.connectTo(g_kbd_pending_addr);
    }
}
#endif // MECK_BLE_KEYBOARD_ENABLED

// ---- Internal accessor (declared in target.h) ----
Meck* meck_get_instance() { return g_the_mesh; }

// ---- P4MeshTables outgoing-mode markers ----
// Called by Meck::sendChannelMessage around its sendGroupMessage call so
// the hash of our just-built packet is captured (not marked seen) and
// relayed copies can pass through hasSeen on every arrival. Implemented
// here (rather than as static methods on P4MeshTables) so MeckMesh.h
// doesn't need to know which P4MeshTables instance is the active one.
extern "C" void meck_tables_begin_outgoing() { g_mesh_tables.beginMarkingOurOutgoing(); }
extern "C" void meck_tables_end_outgoing()   { g_mesh_tables.endMarkingOurOutgoing(); }
extern "C" bool meck_tables_is_our_outgoing(const mesh::Packet* pkt) { return g_mesh_tables.isOurOutgoing(pkt); }

// Companion CLI (MeckCli.cpp): the saved settings it reads and changes, and
// the save that persists them (NVS + SD backup, as every Settings change).
P4NodePrefs* meck_cli_prefs() { return &g_node_prefs; }
void meck_cli_save_prefs()    { g_dataStore.savePrefs(g_node_prefs); }

// Push a UTC epoch into the MeshCore P4RTCClock. Called from
// meck_globals.cpp's meck_clock_set_utc bridge so that GPS-sourced time
// reaches the RTC the Meck class was constructed with (and therefore
// every MeshCore-internal timestamp call plus the UI's top-bar clock,
// which read via mesh->getRTCClock()). Without this, only the
// SoftRtcClock in meck_globals.cpp was updated and g_rtc stayed at its
// boot-time compileTimeEpoch() value.
extern "C" void meck_app_rtc_set(uint32_t epoch) {
    g_rtc.setCurrentTime(epoch);
}

// ---- App init ----
extern "C" bool meck_app_init() {
    printf("meck_app_init: starting\n");

    // 0. Keep the clock across resets (MeshCore PR #1896).
    meck_rtc_restore_after_reset();

    // 0. BQ27220 fuel gauge calibration. LilyGo's main.cpp already wrote
    //    design_capacity=1000 via the wrapper's minimal path; this runs
    //    the full TI procedure to force FCC recalculation. Self-gated, so
    //    after the first successful run it returns in milliseconds.
    meck_battery_calibrate();

    // 0a. Read-only gauge configuration dump for the accuracy
    //     investigation: prints the live registers and the CEDV profile /
    //     config data memory the chip is gauging with. Unseals, reads,
    //     exits CFG_UPDATE without reinit, re-seals.
    //     Parked 2026-08-03: three boots showed the same deterministic
    //     walls (sealed entry refused, default keys rejected in both
    //     orders), and the full-failure path costs ~15 s of boot.
    //     Uncomment to re-run when LilyGo answers on the gauge's
    //     seal state and keys; the code stays in target.cpp.
    // meck_battery_dump_gauge_config();

    // 1. NVS / DataStore
    if (!g_dataStore.begin()) {
        printf("meck_app_init: dataStore.begin() failed\n");
        return false;
    }

    // 2. Try to restore everything from SD if NVS was wiped (e.g. fresh flash)
    g_dataStore.restoreFromSD();

    // 3. Load prefs (or apply variant.h defaults)
    if (!g_dataStore.loadPrefs(g_node_prefs)) {
        printf("meck_app_init: no prefs in NVS, using variant.h defaults\n");
        g_node_prefs.setDefaults();
        g_dataStore.savePrefs(g_node_prefs);
    }

    // 3a. One-shot import from /sdcard/meshcore/import.json if present.
    // Runs after loadPrefs so the import can overlay its name and
    // radio_settings onto the loaded prefs rather than zeroes. If
    // anything was applied, persist the modified prefs back to NVS+SD
    // so the loaded copy reflects the import.
    if (meck_import_from_sd(g_dataStore, g_node_prefs)) {
        g_dataStore.savePrefs(g_node_prefs);
        printf("meck_app_init: import applied, prefs persisted\n");
    }

    // ---- Apply prefs to the live radio ----
    // meck_radio_attach() runs from app_main() before prefs are
    // available, so it boots the radio on variant.h defaults
    // (which are the AU Narrow preset). This is where the user's
    // actual saved preset finally takes effect.
    // Power before params -- radio_set_params programs the SX1262 with the
    // stored TX value (see target.cpp), so store it first.
    radio_set_tx_power(g_node_prefs.tx_power_dbm);
    // radio.rxgain before params: the LR2021 backend applies the gain level
    // for the band radio_set_params tunes to (no-op on the SX1262 build).
    radio_set_rx_boosted_gain(g_node_prefs.rx_boosted_gain != 0);
    radio_set_params(g_node_prefs.freq, g_node_prefs.bw,
                     g_node_prefs.sf,   g_node_prefs.cr);
    meck_set_antenna(g_node_prefs.antenna);
    printf("meck_app_init: applied prefs to radio: "
           "%.3f MHz, BW=%.1f kHz, SF%u, CR=%u, TX=%d dBm\n",
           (double)g_node_prefs.freq, (double)g_node_prefs.bw,
           (unsigned)g_node_prefs.sf, (unsigned)g_node_prefs.cr,
           (int)g_node_prefs.tx_power_dbm); 

    // 4. Construct the Meck mesh
    g_the_mesh = new Meck(radio_driver, g_rng, g_rtc, g_mesh_tables);
    if (!g_the_mesh) {
        printf("meck_app_init: failed to allocate Meck\n");
        return false;
    }

    // 5. Initialize Meck (loads or generates identity, loads channels, contacts)
    g_the_mesh->begin(g_dataStore, g_node_prefs);

#if CONFIG_MECK_LORAFISH
    // 5b. LoRaGotchi: DX visit state and the pet (its files on the SD card)
    lorafish_app_begin(g_node_prefs.node_name, &g_rtc);
#endif

    // 6. Copy bundled notification tones to SD and load tone config
    copyBundledSoundsToSD();
    // copyBundledPicturesToSD();  // disabled for v0.3.8
    g_notif_sounds.begin();

    // 7. BLE companion (ESP-Hosted C6 build). The P4 runs the Bluetooth host,
    //    so this does not need the C6 AT driver. Bluetooth itself starts
    //    later: from meck_ble_boot_start() (main.cpp, once the home screen is
    //    up) when BLE Companion is on in Settings, or from the Settings toggle.
#if MECK_BLE_ENABLED
    // Generate a 6-digit BLE pairing PIN on first use
    if (g_node_prefs.ble_pin == 0) {
        g_node_prefs.ble_pin = 100000 + (esp_random() % 900000);
        if (g_the_mesh) g_the_mesh->getDataStore()->savePrefs(g_node_prefs);
        printf("meck_app_init: generated BLE PIN (masked in log)\n");
    }
    {
        // Advertised name, as Meck on the T-Deck: "MeshCore-" + node name
        char ble_name[48];
        snprintf(ble_name, sizeof(ble_name), "MeshCore-%s", g_node_prefs.node_name);
        g_ble_interface.begin(ble_name, g_node_prefs.ble_pin);
    }
    g_companion.begin(g_the_mesh, &g_ble_interface);
    g_companion.setOnAppSynced(meck_ble_app_synced);   // mark messages read once the app has them
    printf("meck_app_init: BLE companion protocol handler ready (%s in Settings)\n",
           g_node_prefs.ble_enabled != 0 ? "on" : "off");
#endif

    if (g_c6_at) {
        // 8. Initialize WiFi companion transport via C6
        g_wifi_interface.begin(g_c6_at);
        g_wifi_interface.setCredentials(g_node_prefs.wifi_ssid, g_node_prefs.wifi_password);
        g_wifi_companion.begin(g_the_mesh, &g_wifi_interface);

        if (g_node_prefs.wifi_enabled != 0 && g_node_prefs.wifi_ssid[0] != '\0') {
            g_wifi_interface.enable();
            printf("meck_app_init: WiFi companion enabled (IP: %s, port 5000)\n",
                   g_wifi_interface.getIP());
        } else {
            printf("meck_app_init: WiFi companion OFF (pref)\n");
        }

        // 9. Bind the external BLE keyboard host to the C6. Left OFF at boot;
        //    the user turns it on in Settings > BLE Keyboard.
#if MECK_BLE_KEYBOARD_ENABLED
        g_blekbd.begin(g_c6_at);
#endif
    } else {
        printf("meck_app_init: WARNING — meck_ble_bind not called, BLE disabled\n");
    }

    printf("meck_app_init: Meck stack ready\n");
    return true;
}

// ---- Forward declarations for functions defined later ----
extern "C" void meck_drain_pending_voice(void);
static void meck_apply_pending_voice_send(void);
static void meck_voice_begin(void);
static void meck_apply_pending_picture_send(void);

// ---- Mesh task ----
static void meck_task(void* arg) {
    printf("meck_task: started\n");
    while (true) {
        radio_apply_pending_reconfig();
        meck_apply_pending_send();
        meck_apply_pending_send_dm();
        meck_apply_pending_admin_login();
        meck_apply_pending_admin_status();
        meck_apply_pending_admin_cli();
        meck_apply_pending_admin_telemetry();
        meck_apply_pending_admin_neighbours();
        // Voice over LoRa: incoming envelopes and packets (and fetch
        // requests) first, then any send the UI has asked for.
        meck_drain_pending_voice();
        meck_apply_pending_voice_send();
        // Picture transfer disabled for v0.3.8
        // meck_apply_pending_picture_send();
        // USB drive mode: hand the SD card to the computer or take it back.
        // Runs here, between meck_task's own SD saves (MeckUsbDrive.cpp).
        meck_usb_drive_service();
        meck_apply_pending_save();
        if (g_the_mesh) g_the_mesh->applyPendingAdvertSaves();   // adverts kept for Share Contact (16)
#if MECK_BLE_ENABLED
        meck_apply_pending_ble();
#endif
        meck_apply_pending_wifi();
        meck_wifi_check_recovery();
        meck_apply_pending_webfetch();   // Stage 1 web reader plumbing test
#if MECK_BLE_ENABLED
        // BLE companion protocol: drain SDIO, handle app commands
        g_companion.check();
#endif
        // WiFi companion protocol: same, via TCP
        g_wifi_companion.check();

        // External BLE keyboard host: apply queued UI requests, then drive the
        // C6 (SDIO poll + connect/discover state machine + report decode).
#if MECK_BLE_KEYBOARD_ENABLED
        meck_apply_pending_kbd();
        g_blekbd.poll();
#endif

        if (g_the_mesh) {
            g_the_mesh->loop();
        }
#if CONFIG_MECK_LORAFISH
        lorafish_app_service();   // the pet's loop and fish screen input
#endif
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

extern "C" void meck_app_start() {
    if (!g_the_mesh) {
        printf("meck_app_start: Meck not initialized, skipping task spawn\n");
        return;
    }
    meck_voice_begin();   // voice capture + work tasks, before meck_task uses them
    xTaskCreate(meck_task, "meck_task", 16 * 1024, NULL, 3, NULL);
}

// ============================================================================
// Deferred send-message queue (avoids SPI race between LVGL task and meck_task)
// ============================================================================
static volatile bool    g_send_pending     = false;
static volatile uint8_t g_send_pending_ch  = 0;
static char             g_send_pending_text[200] = {};

extern "C" void meck_request_send_text(uint8_t channel_idx, const char* text) {
    if (!text) return;
    g_send_pending_ch = channel_idx;
    strncpy(g_send_pending_text, text, sizeof(g_send_pending_text) - 1);
    g_send_pending_text[sizeof(g_send_pending_text) - 1] = '\0';
    g_send_pending = true;
    printf("meck_request_send_text: queued ch[%d] msg='%s'\n",
           (int)channel_idx, g_send_pending_text);
}

extern "C" void meck_apply_pending_send() {
    if (!g_send_pending) return;
    g_send_pending = false;
    if (!g_the_mesh) return;
    if (g_the_mesh->sendChannelMessage(g_send_pending_ch, g_send_pending_text)) {
        printf(">>> Sent on ch[%d]: %s\n", (int)g_send_pending_ch, g_send_pending_text);
    } else {
        printf(">>> FAILED to send on ch[%d]: %s\n", (int)g_send_pending_ch, g_send_pending_text);
    }
}

// ============================================================================
// Direct-message send bridge
// ----------------------------------------------------------------------------
// LVGL task enqueues a DM via meck_request_send_dm(); meck_task drains via
// meck_apply_pending_send_dm() at the top of its loop. Same SPI-race
// avoidance pattern as meck_request_send_text — the LVGL handler must
// never call Meck::sendDirectMessage directly because that touches the
// radio bus.
//
// One-deep queue (matching the channel-send pattern). DMs are rare enough
// that a deeper queue would just add complexity for no gain; if the user
// taps send twice in quick succession the second tap overwrites the first
// pending entry. That's an edge case where the user is best served by
// seeing only the more recent send.
// ============================================================================
static volatile bool g_dm_send_pending      = false;
static volatile int  g_dm_send_pending_idx  = -1;
static char          g_dm_send_pending_text[200] = {};

// Pending DM send completion — populated by meck_apply_pending_send_dm
// after a successful send, drained by meck_drain_pending_dm_sends()
// from the LVGL task so the UI can write expected_ack back to the
// matching ring slot. One-deep mirrors the send queue; if two sends
// happen between drain cycles the second one overwrites the first's
// pending notification (the actual sends both happened on the radio,
// only the UI status writeback is at risk — and the lookupDMAckStatus
// fallback handles "no expected_ack on bubble" gracefully).
static volatile bool     g_dm_sent_pending      = false;
static volatile int      g_dm_sent_contact_idx  = -1;
static volatile uint32_t g_dm_sent_expected_ack = 0;
static volatile uint32_t g_dm_sent_est_timeout  = 0;

extern "C" void meck_request_send_dm(int contact_idx, const char* text) {
    if (!text) return;
    g_dm_send_pending_idx = contact_idx;
    strncpy(g_dm_send_pending_text, text, sizeof(g_dm_send_pending_text) - 1);
    g_dm_send_pending_text[sizeof(g_dm_send_pending_text) - 1] = '\0';
    g_dm_send_pending = true;
    printf("meck_request_send_dm: queued contact[%d] msg='%s'\n",
           contact_idx, g_dm_send_pending_text);
}

extern "C" void meck_apply_pending_send_dm() {
    if (!g_dm_send_pending) return;
    g_dm_send_pending = false;
    if (!g_the_mesh) return;
    int contact_idx = g_dm_send_pending_idx;
    uint32_t expected_ack = 0;
    // sendDirectMessage's overload takes &est_timeout indirectly via the
    // ack table; we read the captured timeout back from the table after
    // the send returns. Simpler than threading another out-parameter
    // through the public signature.
    if (g_the_mesh->sendDirectMessage(contact_idx, g_dm_send_pending_text,
                                      &expected_ack)) {
        // Capture est_timeout by looking up the entry we just populated.
        // The ack table is small and the entry is the newest write, so
        // an exact lookup gives us the est_timeout_ms.
        bool dummy_acked;
        unsigned long dummy_sent;
        uint32_t est_timeout = 0;
        g_the_mesh->lookupDMAckStatus(expected_ack, dummy_acked, dummy_sent, est_timeout);

        g_dm_sent_contact_idx  = contact_idx;
        g_dm_sent_expected_ack = expected_ack;
        g_dm_sent_est_timeout  = est_timeout;
        g_dm_sent_pending      = true;

        printf(">>> Sent DM to contact[%d]: %s (ack=0x%08X)\n",
               contact_idx, g_dm_send_pending_text, (unsigned)expected_ack);
    } else {
        printf(">>> FAILED to send DM to contact[%d]: %s\n",
               contact_idx, g_dm_send_pending_text);
    }
}

// Callback type: invoked on the LVGL task when a DM send has completed
// on the mesh task. The UI uses this to write expected_ack back into
// the matching outgoing DMMessage in the per-contact ring so future
// renders can poll lookupDMAckStatus and show "Delivered" once the
// ACK lands. contact_idx + expected_ack identify which bubble; the
// UI scans its own ring (newest outgoing message for that contact with
// expected_ack == 0) and fills it in.
typedef void (*meck_dm_sent_cb_t)(int contact_idx,
                                  uint32_t expected_ack,
                                  uint32_t est_timeout_ms);

static meck_dm_sent_cb_t g_dm_sent_cb = nullptr;

extern "C" void meck_register_dm_sent_callback(meck_dm_sent_cb_t cb) {
    g_dm_sent_cb = cb;
    printf("meck_register_dm_sent_callback: %s\n", cb ? "registered" : "cleared");
}

extern "C" void meck_drain_pending_dm_sends() {
    if (!g_dm_sent_pending) return;
    g_dm_sent_pending = false;
    int      idx     = g_dm_sent_contact_idx;
    uint32_t ack     = g_dm_sent_expected_ack;
    uint32_t timeout = g_dm_sent_est_timeout;
    if (g_dm_sent_cb) {
        g_dm_sent_cb(idx, ack, timeout);
    } else {
        printf("meck_drain_pending_dm_sends: no callback for contact[%d]\n", idx);
    }
}

// ============================================================================
// Direct-message receive bridge
// ----------------------------------------------------------------------------
// Pull-based: meck_task fills Meck's pending-DM ring inside onMessageRecv
// (mesh task). The LVGL task calls meck_drain_pending_dms() periodically
// from ui_update_timer_cb, which pops queued DMs and dispatches them to
// the registered callback. The callback therefore runs on the LVGL task
// and can safely touch LVGL state.
//
// One callback slot — the UI registers a single dispatcher and routes
// internally to the right conversation view / inbox unread counter.
// Multiple registrations would just complicate ordering for no benefit.
// ============================================================================
static meck_dm_recv_cb_t g_dm_recv_cb = nullptr;

extern "C" void meck_register_dm_recv_callback(meck_dm_recv_cb_t cb) {
    g_dm_recv_cb = cb;
    printf("meck_register_dm_recv_callback: %s\n", cb ? "registered" : "cleared");
}

extern "C" void meck_drain_pending_dms() {
    if (!g_the_mesh) return;
    // Drain whatever is queued. Each iteration is one ring pop + one
    // callback invocation; cheap enough to run every UI tick (500ms).
    // The UI callback decides whether to redraw, update unread counts,
    // persist, etc.
    Meck::PendingDMRecv dm;
    while (g_the_mesh->drainPendingDM(dm)) {
        if (g_dm_recv_cb) {
            g_dm_recv_cb(dm.from_pub_key, dm.from_name, dm.text,
                         dm.sender_timestamp, dm.path_len, dm.snr_x4);
        } else {
            // No callback registered yet (UI not initialised, or someone
            // unregistered). Log so the message isn't silently lost.
            printf("meck_drain_pending_dms: no callback, dropping DM from %s: %s\n",
                   dm.from_name, dm.text);
        }
    }
}

// ============================================================================
// Room post receive bridge (Piece B)
// ----------------------------------------------------------------------------
// Same pattern as the DM receive bridge. meck_task fills Meck's pending
// post ring inside onSignedMessageRecv; the LVGL task drains here via
// meck_drain_pending_posts() and invokes the registered callback.
// ============================================================================
static meck_post_recv_cb_t g_post_recv_cb = nullptr;

extern "C" void meck_register_post_recv_callback(meck_post_recv_cb_t cb) {
    g_post_recv_cb = cb;
    printf("meck_register_post_recv_callback: %s\n", cb ? "registered" : "cleared");
}

extern "C" void meck_drain_pending_posts() {
    if (!g_the_mesh) return;
    Meck::PendingPostRecv post;
    while (g_the_mesh->drainPendingPost(post)) {
        if (g_post_recv_cb) {
            g_post_recv_cb(post.room_pub_key, post.room_name, post.sender_prefix,
                           post.text, post.sender_timestamp,
                           post.path_len, post.snr_x4);
        } else {
            printf("meck_drain_pending_posts: no callback, dropping post from %s: %s\n",
                   post.room_name, post.text);
        }
    }
}

// ============================================================================
// Repeater Admin bridge
// ----------------------------------------------------------------------------
// Send-side: four one-deep queues, one per request type. LVGL queues via
// meck_request_admin_*; meck_task drains via meck_apply_pending_admin_*
// at the top of its loop. Each apply calls the corresponding Meck::ui*
// method which actually touches the radio.
//
// Send-result notification: a single shared g_admin_send_result_*
// slot is populated after each send attempt (success or failure). The
// LVGL task picks it up on its next tick via the drain dispatcher.
//
// Receive-side: meck_task's onContactResponse / onCommandDataRecv push
// onto Meck's per-type pending rings. meck_drain_pending_admin_responses
// pops each ring and fires the matching registered callback. All
// callbacks run on the LVGL task.
// ============================================================================

// ---- Send queues (one-deep each) ----
static volatile bool g_admin_login_pending     = false;
static volatile int  g_admin_login_contact_idx = -1;
static char          g_admin_login_password[64] = {};

static volatile bool g_admin_status_pending     = false;
static volatile int  g_admin_status_contact_idx = -1;

static volatile bool g_admin_cli_pending     = false;
static volatile int  g_admin_cli_contact_idx = -1;
static char          g_admin_cli_command[160] = {};

static volatile bool g_admin_telemetry_pending     = false;
static volatile int  g_admin_telemetry_contact_idx = -1;

static volatile bool     g_admin_neighbours_pending             = false;
static volatile int      g_admin_neighbours_contact_idx         = -1;
static volatile uint8_t  g_admin_neighbours_count               = 0;
static volatile uint16_t g_admin_neighbours_offset              = 0;
static volatile uint8_t  g_admin_neighbours_order_by            = 0;
static volatile uint8_t  g_admin_neighbours_pubkey_prefix_length = 0;

// ---- Send-result notification slot (one-deep, shared across all types) ----
// Populated by meck_apply_pending_admin_* after each send attempt; drained
// by meck_drain_pending_admin_responses on the LVGL task. If two send
// attempts complete between two LVGL ticks the second overwrites the
// first's notification — acceptable because the UI flow is sequential
// (user can't tap a second admin button before the first lands).
static volatile bool                 g_admin_send_result_pending  = false;
static volatile meck_admin_req_type_t g_admin_send_result_type    = MECK_ADMIN_REQ_LOGIN;
static volatile bool                 g_admin_send_result_success  = false;
static volatile uint32_t             g_admin_send_result_timeout  = 0;

// ---- Callback slots ----
static meck_admin_send_result_cb_t g_admin_send_result_cb = nullptr;
static meck_admin_login_cb_t       g_admin_login_cb       = nullptr;
static meck_admin_status_cb_t      g_admin_status_cb      = nullptr;
static meck_admin_cli_cb_t         g_admin_cli_cb         = nullptr;
static meck_admin_telemetry_cb_t   g_admin_telemetry_cb   = nullptr;
static meck_admin_neighbours_cb_t  g_admin_neighbours_cb  = nullptr;

// ---- Send-queue producers (called by LVGL task) ----

extern "C" void meck_request_admin_login(int contact_idx, const char* password) {
    if (!password) return;
    g_admin_login_contact_idx = contact_idx;
    strncpy(g_admin_login_password, password, sizeof(g_admin_login_password) - 1);
    g_admin_login_password[sizeof(g_admin_login_password) - 1] = '\0';
    g_admin_login_pending = true;
    printf("meck_request_admin_login: queued contact[%d]\n", contact_idx);
}

extern "C" void meck_request_admin_status(int contact_idx) {
    g_admin_status_contact_idx = contact_idx;
    g_admin_status_pending = true;
    printf("meck_request_admin_status: queued contact[%d]\n", contact_idx);
}

extern "C" void meck_request_admin_cli(int contact_idx, const char* command) {
    if (!command) return;
    g_admin_cli_contact_idx = contact_idx;
    strncpy(g_admin_cli_command, command, sizeof(g_admin_cli_command) - 1);
    g_admin_cli_command[sizeof(g_admin_cli_command) - 1] = '\0';
    g_admin_cli_pending = true;
    printf("meck_request_admin_cli: queued contact[%d] cmd='%s'\n",
           contact_idx, g_admin_cli_command);
}

extern "C" void meck_request_admin_telemetry(int contact_idx) {
    g_admin_telemetry_contact_idx = contact_idx;
    g_admin_telemetry_pending = true;
    printf("meck_request_admin_telemetry: queued contact[%d]\n", contact_idx);
}

extern "C" void meck_request_admin_neighbours(int contact_idx,
                                              uint8_t count,
                                              uint16_t offset,
                                              uint8_t order_by,
                                              uint8_t pubkey_prefix_length) {
    g_admin_neighbours_contact_idx          = contact_idx;
    g_admin_neighbours_count                = count;
    g_admin_neighbours_offset               = offset;
    g_admin_neighbours_order_by             = order_by;
    g_admin_neighbours_pubkey_prefix_length = pubkey_prefix_length;
    g_admin_neighbours_pending              = true;
    printf("meck_request_admin_neighbours: queued contact[%d] count=%u "
           "offset=%u order=%u prefix_len=%u\n",
           contact_idx, (unsigned)count, (unsigned)offset,
           (unsigned)order_by, (unsigned)pubkey_prefix_length);
}

// Helper: record a send-result for the LVGL task to pick up on next drain.
// Last-write-wins if two completions happen in the same meck_task loop
// (rare, single-session policy).
static void admin_post_send_result(meck_admin_req_type_t type,
                                    bool success,
                                    uint32_t est_timeout) {
    g_admin_send_result_type    = type;
    g_admin_send_result_success = success;
    g_admin_send_result_timeout = est_timeout;
    g_admin_send_result_pending = true;
}

// ---- Send-queue drains (called by meck_task) ----

extern "C" void meck_apply_pending_admin_login() {
    if (!g_admin_login_pending) return;
    g_admin_login_pending = false;
    if (!g_the_mesh) {
        admin_post_send_result(MECK_ADMIN_REQ_LOGIN, false, 0);
        return;
    }

    int contact_idx = g_admin_login_contact_idx;
    uint32_t est_timeout = 0;
    bool ok = g_the_mesh->uiLoginToRepeater(contact_idx, g_admin_login_password,
                                             est_timeout);

    // Wipe the password buffer post-send. Belt and braces — the buffer
    // is in DRAM and would otherwise hang around indefinitely as a
    // plaintext copy of a credential.
    memset(g_admin_login_password, 0, sizeof(g_admin_login_password));

    admin_post_send_result(MECK_ADMIN_REQ_LOGIN, ok, est_timeout);
    printf(">>> %s admin login to contact[%d], est_timeout=%ums\n",
           ok ? "Sent" : "FAILED",
           contact_idx, (unsigned)est_timeout);
}

extern "C" void meck_apply_pending_admin_status() {
    if (!g_admin_status_pending) return;
    g_admin_status_pending = false;
    if (!g_the_mesh) {
        admin_post_send_result(MECK_ADMIN_REQ_STATUS, false, 0);
        return;
    }

    int contact_idx = g_admin_status_contact_idx;
    uint32_t est_timeout = 0;
    bool ok = g_the_mesh->uiSendStatusRequest(contact_idx, est_timeout);

    admin_post_send_result(MECK_ADMIN_REQ_STATUS, ok, est_timeout);
    printf(">>> %s admin status request to contact[%d], est_timeout=%ums\n",
           ok ? "Sent" : "FAILED",
           contact_idx, (unsigned)est_timeout);
}

extern "C" void meck_apply_pending_admin_cli() {
    if (!g_admin_cli_pending) return;
    g_admin_cli_pending = false;
    if (!g_the_mesh) {
        admin_post_send_result(MECK_ADMIN_REQ_CLI, false, 0);
        return;
    }

    int contact_idx = g_admin_cli_contact_idx;
    uint32_t est_timeout = 0;
    bool ok = g_the_mesh->uiSendCliCommand(contact_idx, g_admin_cli_command,
                                            est_timeout);

    admin_post_send_result(MECK_ADMIN_REQ_CLI, ok, est_timeout);
    printf(">>> %s admin CLI to contact[%d] '%s', est_timeout=%ums\n",
           ok ? "Sent" : "FAILED",
           contact_idx, g_admin_cli_command, (unsigned)est_timeout);
}

extern "C" void meck_apply_pending_admin_telemetry() {
    if (!g_admin_telemetry_pending) return;
    g_admin_telemetry_pending = false;
    if (!g_the_mesh) {
        admin_post_send_result(MECK_ADMIN_REQ_TELEMETRY, false, 0);
        return;
    }

    int contact_idx = g_admin_telemetry_contact_idx;
    uint32_t est_timeout = 0;
    bool ok = g_the_mesh->uiSendTelemetryRequest(contact_idx, est_timeout);

    admin_post_send_result(MECK_ADMIN_REQ_TELEMETRY, ok, est_timeout);
    printf(">>> %s admin telemetry request to contact[%d], est_timeout=%ums\n",
           ok ? "Sent" : "FAILED",
           contact_idx, (unsigned)est_timeout);
}

extern "C" void meck_apply_pending_admin_neighbours() {
    if (!g_admin_neighbours_pending) return;
    g_admin_neighbours_pending = false;
    if (!g_the_mesh) {
        admin_post_send_result(MECK_ADMIN_REQ_NEIGHBOURS, false, 0);
        return;
    }

    int      contact_idx = g_admin_neighbours_contact_idx;
    uint8_t  count       = g_admin_neighbours_count;
    uint16_t offset      = g_admin_neighbours_offset;
    uint8_t  order_by    = g_admin_neighbours_order_by;
    uint8_t  prefix_len  = g_admin_neighbours_pubkey_prefix_length;
    uint32_t est_timeout = 0;
    bool ok = g_the_mesh->uiSendNeighboursRequest(contact_idx, count, offset,
                                                   order_by, prefix_len,
                                                   est_timeout);

    admin_post_send_result(MECK_ADMIN_REQ_NEIGHBOURS, ok, est_timeout);
    printf(">>> %s admin neighbours request to contact[%d] count=%u offset=%u "
           "order=%u prefix_len=%u, est_timeout=%ums\n",
           ok ? "Sent" : "FAILED",
           contact_idx, (unsigned)count, (unsigned)offset,
           (unsigned)order_by, (unsigned)prefix_len,
           (unsigned)est_timeout);
}

extern "C" void meck_admin_clear_session() {
    if (!g_the_mesh) return;
    g_the_mesh->clearAdminSession();
    // Also wipe any pending requests so a stale queue can't trigger
    // sends to a contact the UI thinks it's no longer admin'd on.
    g_admin_login_pending      = false;
    g_admin_status_pending     = false;
    g_admin_cli_pending        = false;
    g_admin_telemetry_pending  = false;
    g_admin_neighbours_pending = false;
    memset(g_admin_login_password, 0, sizeof(g_admin_login_password));
    printf("meck_admin_clear_session: cleared\n");
}

// ---- Callback registration ----

extern "C" void meck_register_admin_send_result_callback(meck_admin_send_result_cb_t cb) {
    g_admin_send_result_cb = cb;
    printf("meck_register_admin_send_result_callback: %s\n", cb ? "registered" : "cleared");
}

extern "C" void meck_register_admin_login_callback(meck_admin_login_cb_t cb) {
    g_admin_login_cb = cb;
    printf("meck_register_admin_login_callback: %s\n", cb ? "registered" : "cleared");
}

extern "C" void meck_register_admin_status_callback(meck_admin_status_cb_t cb) {
    g_admin_status_cb = cb;
    printf("meck_register_admin_status_callback: %s\n", cb ? "registered" : "cleared");
}

extern "C" void meck_register_admin_cli_callback(meck_admin_cli_cb_t cb) {
    g_admin_cli_cb = cb;
    printf("meck_register_admin_cli_callback: %s\n", cb ? "registered" : "cleared");
}

extern "C" void meck_register_admin_telemetry_callback(meck_admin_telemetry_cb_t cb) {
    g_admin_telemetry_cb = cb;
    printf("meck_register_admin_telemetry_callback: %s\n", cb ? "registered" : "cleared");
}

extern "C" void meck_register_admin_neighbours_callback(meck_admin_neighbours_cb_t cb) {
    g_admin_neighbours_cb = cb;
    printf("meck_register_admin_neighbours_callback: %s\n", cb ? "registered" : "cleared");
}

// ---- Response drain (LVGL task, called from ui_update_timer_cb) ----

extern "C" void meck_drain_pending_admin_responses() {
    if (!g_the_mesh) return;

    // Send-result notification first — UI uses this to dismiss
    // "Sending..." spinners and start countdowns. Single-shot per
    // tick; if two completions happened between ticks, only the most
    // recent surfaces (acceptable for sequential admin flow).
    if (g_admin_send_result_pending) {
        g_admin_send_result_pending = false;
        meck_admin_req_type_t type = g_admin_send_result_type;
        bool                  ok   = g_admin_send_result_success;
        uint32_t              t    = g_admin_send_result_timeout;
        if (g_admin_send_result_cb) {
            g_admin_send_result_cb(type, ok, t);
        }
    }

    // Login responses
    {
        Meck::PendingAdminLogin r;
        while (g_the_mesh->drainPendingAdminLogin(r)) {
            if (g_admin_login_cb) {
                g_admin_login_cb(r.success, r.is_admin, r.permissions,
                                 r.fw_ver_level, r.clock_tag, r.contact_idx);
            } else {
                printf("meck_drain_pending_admin_responses: no login callback, "
                       "dropping result success=%d contact=%d\n",
                       r.success ? 1 : 0, r.contact_idx);
            }
        }
    }

    // Status responses
    {
        Meck::PendingAdminStatus r;
        while (g_the_mesh->drainPendingAdminStatus(r)) {
            if (g_admin_status_cb) {
                g_admin_status_cb(&r.stats, r.clock_tag, r.contact_idx);
            } else {
                printf("meck_drain_pending_admin_responses: no status callback, "
                       "dropping result contact=%d\n", r.contact_idx);
            }
        }
    }

    // CLI responses
    {
        Meck::PendingAdminCli r;
        while (g_the_mesh->drainPendingAdminCli(r)) {
            if (g_admin_cli_cb) {
                g_admin_cli_cb(r.text, r.contact_idx);
            } else {
                printf("meck_drain_pending_admin_responses: no CLI callback, "
                       "dropping response contact=%d\n", r.contact_idx);
            }
        }
    }

    // Telemetry responses
    {
        Meck::PendingAdminTelemetry r;
        while (g_the_mesh->drainPendingAdminTelemetry(r)) {
            if (g_admin_telemetry_cb) {
                g_admin_telemetry_cb(r.lpp, r.lpp_len, r.clock_tag, r.contact_idx);
            } else {
                printf("meck_drain_pending_admin_responses: no telemetry callback, "
                       "dropping response contact=%d\n", r.contact_idx);
            }
        }
    }

    // Neighbours responses. The PendingAdminNeighbours.entries field is
    // a NeighbourEntry struct array on Meck's side, but the C-API
    // exposes the page as a packed byte blob (prefix[4] + secs_ago[4]
    // + snr[1] per entry = 9 bytes) so callers don't need to depend
    // on Meck's internal struct layout. Pack on the way out.
    {
        Meck::PendingAdminNeighbours r;
        while (g_the_mesh->drainPendingAdminNeighbours(r)) {
            if (g_admin_neighbours_cb) {
                uint8_t packed[Meck::MECK_NEIGHBOURS_MAX_PAGE * 9];
                uint8_t* p = packed;
                for (uint16_t i = 0; i < r.page_count; i++) {
                    const Meck::NeighbourEntry& e = r.entries[i];
                    memcpy(p, e.prefix, 4); p += 4;
                    memcpy(p, &e.secs_ago, 4); p += 4;
                    *p = (uint8_t)e.snr_x4; p += 1;
                }
                g_admin_neighbours_cb(r.total_count, r.page_count, r.offset,
                                      packed, r.contact_idx);
            } else {
                printf("meck_drain_pending_admin_responses: no neighbours callback, "
                       "dropping response contact=%d total=%u page=%u offset=%u\n",
                       r.contact_idx,
                       (unsigned)r.total_count,
                       (unsigned)r.page_count,
                       (unsigned)r.offset);
            }
        }
    }
}

// ============================================================================
// Deferred SD-save queue for channel messages
// ----------------------------------------------------------------------------
// Ring-write call sites in MeckMesh enqueue completed messages; meck_task
// drains the queue and writes each record to SD via P4DataStore. SD writes
// never block LVGL or receive paths.
//
// Each entry carries (channel_idx, ring_idx, msg_copy):
//   - msg_copy holds the in-memory state captured at enqueue time, which
//     includes timestamp, heard_count, file_offset, and the text.
//   - ring_idx is the index of the source ring slot, used to write the
//     resulting file_offset back to the live ring after an initial append.
//
// On drain, the action depends on msg_copy.file_offset:
//   - file_offset == 0  → initial append. Capture the position returned
//                         by appendChannelMessageRecord and write it back
//                         to the live ring slot (guarded by timestamp so a
//                         ring-overwrite race can't clobber a newer entry).
//   - file_offset != 0  → in-place rewrite at that offset. Used when a
//                         flood echo bumps heard_count on an already-
//                         persisted message; avoids appending duplicates.
//
// Queue size 16: at typical channel-message arrival rates (~1/sec) the
// drain stays empty most of the time. On overflow we drop the oldest
// pending save and log it; the message is still in the in-RAM ring and
// visible until reboot, just not persisted.
// ============================================================================
#define MECK_SAVE_QUEUE_SIZE 16

struct PendingSaveEntry {
    uint8_t channel_idx;
    int     ring_idx;        // location in the source ring (for offset writeback)
    P4ChannelMessage msg;    // captured state (timestamp, heard_count, file_offset, text)
};

static PendingSaveEntry g_save_queue[MECK_SAVE_QUEUE_SIZE];
static volatile int g_save_head = 0;  // next slot to write (producer)
static volatile int g_save_tail = 0;  // next slot to read  (consumer)

extern "C" void meck_request_save_message(uint8_t channel_idx, int ring_idx,
                                          const P4ChannelMessage* msg) {
    if (!msg) return;

    // Dedup: if an entry for this (channel, ring slot) is already pending,
    // skip — the drain will read fresh state via buildMessageRecordSnapshot
    // and pick up whatever the latest heard_count is at drain time. This
    // matters for sent messages: each flood echo would otherwise enqueue
    // another save, and a busy mesh could trivially overflow a 16-deep
    // queue when several repeaters re-broadcast the same packet.
    for (int i = g_save_tail; i != g_save_head; i = (i + 1) % MECK_SAVE_QUEUE_SIZE) {
        if (g_save_queue[i].channel_idx == channel_idx &&
            g_save_queue[i].ring_idx    == ring_idx) {
            return;
        }
    }

    int next_head = (g_save_head + 1) % MECK_SAVE_QUEUE_SIZE;
    if (next_head == g_save_tail) {
        // Queue full — drop oldest pending save by advancing tail.
        g_save_tail = (g_save_tail + 1) % MECK_SAVE_QUEUE_SIZE;
        printf("meck_save: queue full, dropping oldest pending save\n");
    }

    g_save_queue[g_save_head].channel_idx = channel_idx;
    g_save_queue[g_save_head].ring_idx    = ring_idx;
    g_save_queue[g_save_head].msg         = *msg;
    g_save_head = next_head;
}

extern "C" void meck_apply_pending_save() {
    if (g_save_tail == g_save_head) return;  // queue empty
    if (!g_the_mesh) return;
    // USB drive mode: the SD card is with the computer. Leave the saves
    // queued (up to MECK_SAVE_QUEUE_SIZE - 1, oldest dropped beyond that as
    // usual) and write them once the card is back.
    if (meck_usb_drive_card_away()) return;
    P4DataStore* store = g_the_mesh->getDataStore();
    if (!store) return;

    // Drain everything pending. Each iteration is one fopen/fwrite/fclose
    // (~1-3 ms on a healthy SD card), so draining 16 entries is well under
    // a 100ms budget.
    while (g_save_tail != g_save_head) {
        PendingSaveEntry& e = g_save_queue[g_save_tail];

        // Snapshot the live ring slot at drain time. This captures the
        // latest heard_count and the current file_offset (which may have
        // been written back by a previous drain pass for the same slot).
        // The expected_timestamp (taken from the enqueue-time copy) guards
        // against ring-slot reuse: if the slot has been overwritten by a
        // newer message with a different timestamp, snapshot fails and we
        // skip this entry rather than persist stale or wrong-slot data.
        P4MsgFileRecord rec;
        uint32_t file_offset = 0;
        bool ok_snap = g_the_mesh->buildMessageRecordSnapshot(
            e.channel_idx, e.ring_idx, e.msg.timestamp, &rec, &file_offset);

        if (!ok_snap) {
            printf("meck_save: ring slot ch[%u] idx[%d] no longer holds ts=%u, "
                   "skipping persist\n",
                   (unsigned)e.channel_idx, e.ring_idx,
                   (unsigned)e.msg.timestamp);
            g_save_tail = (g_save_tail + 1) % MECK_SAVE_QUEUE_SIZE;
            continue;
        }

        // History files are keyed by channel identity, not slot. Resolve
        // the slot to its current occupant's ident at drain time; if the
        // slot has emptied since enqueue, skip rather than write into a
        // wrong or orphaned file.
        uint32_t ident = g_the_mesh->channelIdentAt(e.channel_idx);
        if (ident == 0) {
            printf("meck_save: ch[%u] slot empty at drain, skipping persist\n",
                   (unsigned)e.channel_idx);
            g_save_tail = (g_save_tail + 1) % MECK_SAVE_QUEUE_SIZE;
            continue;
        }

        if (file_offset != 0) {
            // In-place rewrite — message has been appended before. Most
            // common reason to reach this branch is a heard_count bump
            // triggered by a flood echo of one of our own sends.
            store->rewriteChannelMessageRecord(
                ident,
                P4_MSG_FILE_MAGIC, P4_MSG_FILE_VERSION,
                file_offset,
                (uint16_t)sizeof(P4MsgFileRecord),
                &rec);
        } else {
            // Initial append. Capture the offset where the record was
            // placed, then write it back to the live ring slot so future
            // updates can target the same record in-place.
            uint32_t new_offset = 0;
            bool ok = store->appendChannelMessageRecord(
                ident,
                P4_MSG_FILE_MAGIC, P4_MSG_FILE_VERSION,
                (uint16_t)sizeof(P4MsgFileRecord),
                &rec,
                &new_offset);
            if (ok && new_offset != 0) {
                // Guarded by expected timestamp inside setMessageFileOffset:
                // if the ring slot has been overwritten between snapshot
                // and writeback, the update is silently skipped.
                g_the_mesh->setMessageFileOffset(
                    e.channel_idx, e.ring_idx,
                    e.msg.timestamp, new_offset);
            }
        }

        g_save_tail = (g_save_tail + 1) % MECK_SAVE_QUEUE_SIZE;
    }
}

// ============================================================================
// Config export bridge for UI thread
// ----------------------------------------------------------------------------
// MeckUI.cpp doesn't directly see g_dataStore or g_node_prefs (both are
// static to this translation unit), so this extern "C" wrapper passes them
// through to meck_export_to_sd. Same pattern as meck_get_instance() for
// the mesh.
// ============================================================================

// ============================================================================
// Voice over LoRa bridge (all on meck_task)
// ----------------------------------------------------------------------------
// Receive: meck_drain_pending_voice() pops VE3 envelopes and raw 0x56 / 0x72
// packets from the Meck pending rings. Voice packets are reassembled by
// MeckVoice; a complete note goes to MeckVoice's work task, which decodes it
// into the inbox. Fetch requests (0x72) are served here from the cached
// outgoing session, as Meck (T-Deck) and Meck Watch serve them.
//
// Voice by flood (Nov 2026, as Meck Watch): channel notes on #voice and
// a contact's voice requests are handled by the MeckMesh handlers set in
// meck_voice_begin(); a status request is answered with a report.
//
// Send: the LVGL task queues a send with meck_request_voice_send().
// meck_apply_pending_voice_send() sends to #voice as channel data, or to
// a contact as voice requests: along its direct path if it has one,
// otherwise by private flood, both scoped to MECK_VOICE_REGION, 3 s apart.
// It then waits for the contact's report and resends anything missing by
// flood. Raw VE3 notes are no longer sent (still received).
// ============================================================================

#include "MeckVoice.h"

static MeckVoice g_meck_voice;

MeckVoice* meck_get_voice_instance() { return &g_meck_voice; }

// Voice send status for UI polling (same values in MeckUI.cpp)
#define VOICE_SEND_IDLE           0
#define VOICE_SEND_SENDING        1   // to a contact: queued, waiting for its report
#define VOICE_SEND_CHANNEL_SENT   2   // to #voice: every packet queued
#define VOICE_SEND_DELIVERED      3   // the contact confirmed every packet
#define VOICE_SEND_NO_REPLY       4   // no report from the contact
#define VOICE_SEND_PARTIAL        5   // the contact confirmed some packets
#define VOICE_SEND_FAILED         6
#define VOICE_SEND_NO_CHANNEL     7   // #voice not added
#define VOICE_PICK_CHANNEL        (-2)  // send-to list row for #voice
static volatile int g_voice_send_status = VOICE_SEND_IDLE;
static volatile int g_voice_send_total  = 0;   // packets in the note being sent
static volatile int g_voice_send_confirmed = 0; // packets the contact confirmed
extern "C" int meck_voice_send_get_status() { return g_voice_send_status; }
extern "C" int meck_voice_send_get_packets() { return g_voice_send_total; }
extern "C" int meck_voice_send_get_confirmed() { return g_voice_send_confirmed; }

// ---- Voice by flood: an outgoing note to a contact (meck_task) ----
// Along the direct path first if the contact has one, otherwise by private
// flood scoped to MECK_VOICE_REGION. The last packet asks for a report;
// anything the contact doesn't confirm is resent by flood (as Meck Watch).
#define VOICE_PACKET_GAP_MS   3000    // between packets
#define VOICE_REPORT_WAIT_MS  20000   // after the last packet is due out
#define VOICE_MAX_RESENDS     2       // flood resend rounds after the first send

static struct {
    bool     active;
    int      contactIdx;
    uint8_t  total;
    uint16_t confirmed;
    uint8_t  resends;
    bool     statusAsked;
    bool     gotReport;
    uint32_t waitUntil;       // ms (esp_timer)
} g_voice_tx;

static uint32_t voice_now_ms() { return (uint32_t)(esp_timer_get_time() / 1000ULL); }

static int voice_count_bits(uint16_t m) { int n = 0; while (m) { n += m & 1; m >>= 1; } return n; }

static uint16_t voice_tx_all() {
    return (g_voice_tx.total >= 16) ? 0xFFFF : (uint16_t)((1u << g_voice_tx.total) - 1);
}

// Voice channel message (header or data).
static void voice_channel_cb(const uint8_t* data, uint8_t len) {
    g_meck_voice.onChannelVoice(data, len);
}

// Voice request from a contact; the returned report goes back as a response.
static uint8_t voice_request_cb(const ContactInfo& from, const uint8_t* data, uint8_t len,
                                uint8_t* reply) {
    return g_meck_voice.onContactVoice(from.name, data, len, reply);
}

// A contact's report on the note we sent.
static bool voice_response_cb(const ContactInfo& from, const uint8_t* data, uint8_t len) {
    if (!g_voice_tx.active) return false;
    uint16_t bitmap = 0;
    uint8_t total = 0;
    if (!g_meck_voice.parseReport(data, len, bitmap, total)) return false;
    g_voice_tx.confirmed |= bitmap;
    g_voice_tx.gotReport = true;
    g_voice_send_confirmed = voice_count_bits(g_voice_tx.confirmed & voice_tx_all());
    printf("Voice: report from %s: bitmap 0x%04X of %d packets\n", from.name, bitmap, total);
    return true;
}

static void meck_voice_begin(void) {
    g_meck_voice.begin();
    if (g_the_mesh) {
        g_the_mesh->setVoiceChannelHandler(voice_channel_cb);
        g_the_mesh->setVoiceRequestHandler(voice_request_cb);
        g_the_mesh->setVoiceResponseHandler(voice_response_cb);
    }
}

// ---- Receive drain + fetch serving (meck_task) ----
extern "C" void meck_drain_pending_voice() {
    if (!g_the_mesh) return;

    // Drain VE3 envelopes
    Meck::PendingVoiceEnvelope ve;
    while (g_the_mesh->drainPendingVoiceEnvelope(ve)) {
        g_meck_voice.onVE3Received(ve.senderName, ve.ve3Text);
    }

    // Drain voice data packets and fetch requests
    Meck::PendingVoicePacket pkt;
    while (g_the_mesh->drainPendingVoicePacket(pkt)) {
        uint8_t magic = pkt.data[0];
        if (magic == VOICE_PKT_MAGIC && pkt.len > 6) {
            g_meck_voice.onVoicePacketReceived(pkt.data, pkt.len);
        } else if (magic == VOICE_FETCH_MAGIC && pkt.len >= 6) {
            // Fetch request: [0x72][sessionId:4B][flags:1B][requesterKey6:6B]
            // [missingCount:1B][indices...]. Served in full, as Meck does.
            uint32_t sessionId;
            memcpy(&sessionId, &pkt.data[1], 4);
            printf("Voice: fetch request for session 0x%08lX\n", (unsigned long)sessionId);
            if (!g_meck_voice.hasOutSession(sessionId)) {
                printf("Voice: no cached session 0x%08lX for fetch\n", (unsigned long)sessionId);
                continue;
            }
            if (pkt.len < 12) continue;
            ContactInfo* requester = g_the_mesh->lookupContactByPubKey(&pkt.data[6], 6);
            if (!requester || requester->out_path_len == OUT_PATH_UNKNOWN) {
                printf("Voice: fetch requester not found or no direct path\n");
                continue;
            }
            int totalPkts = g_meck_voice.outPacketCount();
            for (int p = 0; p < totalPkts; p++) {
                uint8_t pktBuf[184];
                int pktLen = g_meck_voice.buildVoicePacket(pktBuf, sizeof(pktBuf), sessionId, p);
                if (pktLen <= 0) continue;
                mesh::Packet* raw = g_the_mesh->createRawData(pktBuf, pktLen);
                if (raw) g_the_mesh->sendDirect(raw, requester->out_path,
                                                requester->out_path_len, p * 100);
            }
            printf("Voice: served %d packets to %s\n", totalPkts, requester->name);
        }
    }

    // A complete incoming note goes to the work task to be decoded and saved.
    g_meck_voice.pollIncomingHandoff();
}

// ---- Voice send queue (LVGL -> meck_task) ----
static volatile bool g_voice_send_pending       = false;
static volatile int  g_voice_send_contact_idx   = -1;

// contact_idx: a contact, or VOICE_PICK_CHANNEL for #voice.
extern "C" void meck_request_voice_send(int contact_idx) {
    g_voice_send_status = VOICE_SEND_IDLE;   // a new send: forget the last result
    g_voice_send_confirmed = 0;
    g_voice_send_contact_idx = contact_idx;
    g_voice_send_pending = true;
    printf("meck_request_voice_send: queued to contact[%d]\n", contact_idx);
}

static ContactInfo* voice_tx_contact() {
    ContactInfo ci;
    if (!g_the_mesh->getContactByIdx((uint32_t)g_voice_tx.contactIdx, ci)) return nullptr;
    return g_the_mesh->lookupContactByPubKey(ci.id.pub_key, PUB_KEY_SIZE);
}

// Queues the packets in 'which' as voice requests to the contact, the last
// one asking for a report. Returns how many were queued.
static int voice_tx_queue(const ContactInfo& to, uint16_t which, bool direct) {
    int last = -1;
    for (int p = 0; p < g_voice_tx.total; p++) if (which & (1 << p)) last = p;
    uint8_t buf[184];
    int queued = 0;
    for (int p = 0; p < g_voice_tx.total; p++) {
        if (!(which & (1 << p))) continue;
        int n = g_meck_voice.buildFloodData(buf, sizeof(buf), p, p == last);
        uint32_t delayMs = (uint32_t)queued * VOICE_PACKET_GAP_MS;
        if (n > 0 && g_the_mesh->voiceSendRequest(to, buf, (uint8_t)n, delayMs, direct)) queued++;
    }
    g_voice_tx.gotReport = false;
    g_voice_tx.statusAsked = false;
    g_voice_tx.waitUntil = voice_now_ms() + (queued > 0 ? (queued - 1) : 0) * VOICE_PACKET_GAP_MS
                           + VOICE_REPORT_WAIT_MS;
    printf("Voice: queued %d packets to %s (%s)\n", queued, to.name,
           direct ? "direct" : "flood " MECK_VOICE_REGION);
    return queued;
}

static void voice_tx_finish(int status) {
    g_voice_tx.active = false;
    g_voice_send_confirmed = voice_count_bits(g_voice_tx.confirmed & voice_tx_all());
    g_voice_send_status = status;
    printf("Voice: send finished, status %d, %d/%d confirmed\n",
           status, g_voice_send_confirmed, g_voice_tx.total);
}

// Every meck_task pass while a note to a contact waits on its report.
static void voice_tx_service() {
    if (!g_voice_tx.active) return;
    ContactInfo* to = voice_tx_contact();
    if (!to) { voice_tx_finish(VOICE_SEND_FAILED); return; }
    uint16_t missing = voice_tx_all() & ~g_voice_tx.confirmed;
    if (missing == 0) { voice_tx_finish(VOICE_SEND_DELIVERED); return; }

    bool timedOut = (int32_t)(voice_now_ms() - g_voice_tx.waitUntil) > 0;
    if (!g_voice_tx.gotReport && !timedOut) return;   // still waiting

    if (!g_voice_tx.gotReport && !g_voice_tx.statusAsked) {
        // No report: ask what arrived (by flood) before resending anything.
        uint8_t buf[16];
        int n = g_meck_voice.buildStatusRequest(buf, sizeof(buf));
        if (n > 0) g_the_mesh->voiceSendRequest(*to, buf, (uint8_t)n, 0, false);
        g_voice_tx.statusAsked = true;
        g_voice_tx.waitUntil = voice_now_ms() + VOICE_REPORT_WAIT_MS;
        printf("Voice: no report from %s, asking by flood\n", to->name);
        return;
    }

    if (g_voice_tx.resends < VOICE_MAX_RESENDS) {
        g_voice_tx.resends++;
        printf("Voice: resend round %d, missing 0x%04X\n", g_voice_tx.resends, missing);
        voice_tx_queue(*to, missing, false);
        return;
    }

    voice_tx_finish(g_voice_tx.confirmed ? VOICE_SEND_PARTIAL : VOICE_SEND_NO_REPLY);
}

// To #voice: a header (sender name, packet count), then the packets,
// as channel data flood-scoped to MECK_VOICE_REGION, 3 s apart. No
// confirmation comes back.
static void voice_send_channel(uint32_t sessionId, int total) {
    int vidx = g_the_mesh->findVoiceChannel();
    if (vidx < 0) {
        printf("Voice: no " MECK_VOICE_CHANNEL " channel\n");
        g_voice_send_status = VOICE_SEND_NO_CHANNEL;
        return;
    }
    uint8_t buf[184];
    const char* myName = g_node_prefs.node_name;
    int n = g_meck_voice.buildFloodHeader(buf, sizeof(buf), myName);
    bool hdrOk = n > 0 && g_the_mesh->voiceSendChannel(vidx, buf, (uint8_t)n, 0);
    int sent = 0;
    for (int p = 0; p < total; p++) {
        n = g_meck_voice.buildFloodData(buf, sizeof(buf), p, false);
        uint32_t delayMs = VOICE_PACKET_GAP_MS + (uint32_t)p * VOICE_PACKET_GAP_MS;
        if (n > 0 && g_the_mesh->voiceSendChannel(vidx, buf, (uint8_t)n, delayMs)) sent++;
    }
    printf("Voice: channel header %s, queued %d/%d packets on %s (%s)\n",
           hdrOk ? "OK" : "FAIL", sent, total, MECK_VOICE_CHANNEL, MECK_VOICE_REGION);
    g_voice_send_status = (hdrOk && sent == total) ? VOICE_SEND_CHANNEL_SENT : VOICE_SEND_FAILED;
}

static void meck_voice_send_start() {
    if (!g_voice_send_pending) return;
    g_voice_send_pending = false;
    if (!g_the_mesh) return;

    int contact_idx = g_voice_send_contact_idx;

    // Cache the selected note as the outgoing session (also kept 15 minutes
    // for VE3 fetch requests).
    uint32_t sessionId = (uint32_t)(esp_timer_get_time() & 0xFFFFFFFF);
    int total = g_meck_voice.prepareOutSession(sessionId);
    if (total <= 0) {
        printf("Voice: no valid Codec2 data to send\n");
        g_voice_send_status = VOICE_SEND_FAILED;
        return;
    }
    g_voice_send_total = total;

    if (contact_idx == VOICE_PICK_CHANNEL) {
        voice_send_channel(sessionId, total);
        return;
    }

    ContactInfo ci;
    ContactInfo* to = nullptr;
    if (g_the_mesh->getContactByIdx((uint32_t)contact_idx, ci)) {
        to = g_the_mesh->lookupContactByPubKey(ci.id.pub_key, PUB_KEY_SIZE);
    }
    if (!to) {
        g_voice_send_status = VOICE_SEND_FAILED;
        return;
    }
    memset(&g_voice_tx, 0, sizeof(g_voice_tx));
    g_voice_tx.active = true;
    g_voice_tx.contactIdx = contact_idx;
    g_voice_tx.total = (uint8_t)total;
    bool direct = (to->out_path_len != OUT_PATH_UNKNOWN);
    int queued = voice_tx_queue(*to, voice_tx_all(), direct);
    if (queued == total) {
        g_voice_send_status = VOICE_SEND_SENDING;
    } else {
        g_voice_tx.active = false;
        g_voice_send_status = VOICE_SEND_FAILED;
    }
}

static void meck_apply_pending_voice_send() {
    meck_voice_send_start();
    voice_tx_service();
}

// ============================================================================
// Picture transfer over channel messages
// ============================================================================

#include "MeckPicture.h"

static MeckPictureSend g_pic_send;
static MeckPictureRecv g_pic_recv;

// Drain pending picture chunks from MeckMesh ring (called from LVGL task)
extern "C" void meck_drain_pending_pictures() {
    if (!g_the_mesh) return;

    Meck::PendingPicChunk pc;
    while (g_the_mesh->drainPendingPicChunk(pc)) {
        bool complete = g_pic_recv.onChunkReceived(pc.text, pc.sender);
        if (complete) {
            char pic_path[128] = {};
            if (g_pic_recv.saveToSD(pic_path, sizeof(pic_path))) {
                printf("PicRecv: complete, injecting [PIC:%s] on ch[%d]\n",
                       pic_path, pc.channel_idx);
                // Inject a single [PIC:path] message into the channel ring
                char pic_msg[160];
                snprintf(pic_msg, sizeof(pic_msg), "[PIC:%s]", pic_path);
                g_the_mesh->injectChannelMessage(pc.channel_idx, pic_msg);
            }
        }
    }
}

// Request a picture send (called from LVGL task)
static volatile bool g_pic_send_pending = false;
static volatile uint8_t g_pic_send_ch_idx = 0;
static char g_pic_send_path[128] = {};

extern "C" void meck_request_picture_send(uint8_t ch_idx, const char *filepath) {
    strncpy(g_pic_send_path, filepath, sizeof(g_pic_send_path) - 1);
    g_pic_send_path[sizeof(g_pic_send_path) - 1] = '\0';
    g_pic_send_ch_idx = ch_idx;
    g_pic_send_pending = true;
    printf("meck_request_picture_send: queued %s on ch[%d]\n", filepath, ch_idx);
}

// Tick: start pending send or send next chunk
static void meck_apply_pending_picture_send() {
    // Start new send
    if (g_pic_send_pending && !g_pic_send.active) {
        g_pic_send_pending = false;
        g_pic_send.start(g_pic_send_ch_idx, g_pic_send_path);
    }

    // Send next chunk if ready
    if (g_pic_send.active && g_pic_send.isReady() && g_the_mesh) {
        bool was_active = g_pic_send.active;
        char msg[200];
        const char *chunk = g_pic_send.buildNextChunk(msg, sizeof(msg));
        if (chunk) {
            g_the_mesh->sendChannelMessage(g_pic_send.channel_idx, chunk);
        }
        // All chunks sent — inject a single [PIC:path] into the sender's
        // own channel ring so they see the image in their chat.
        if (was_active && !g_pic_send.active && g_the_mesh) {
            char pic_msg[160];
            snprintf(pic_msg, sizeof(pic_msg), "[PIC:%s]", g_pic_send_path);
            g_the_mesh->injectChannelMessage(g_pic_send_ch_idx, pic_msg);
            printf("PicSend: complete, injected local [PIC:%s]\n", g_pic_send_path);
        }
    }
}

// Process an incoming channel message for picture chunks.
// Returns true if the message is a picture chunk (caller can suppress display).
extern "C" bool meck_picture_on_channel_msg(const char *text, const char *sender,
                                             char *pic_path_out, int pic_path_len) {
    if (!text || strncmp(text, PIC_CHUNK_MARKER, PIC_CHUNK_MARKER_LEN) != 0)
        return false;

    bool complete = g_pic_recv.onChunkReceived(text, sender);
    if (complete) {
        g_pic_recv.saveToSD(pic_path_out, pic_path_len);
    } else {
        pic_path_out[0] = '\0';
    }
    return true;
}

extern "C" bool meck_picture_is_sending() {
    return g_pic_send.active;
}

extern "C" int meck_picture_send_progress_pct() {
    if (!g_pic_send.active) return 100;
    return g_pic_send.next_chunk * 100 / g_pic_send.total_chunks;
}

extern "C" bool meck_export_to_sd_with_flags(uint32_t flags,
                                             char* out_path,
                                             size_t out_path_size) {
    return meck_export_to_sd(g_dataStore, g_node_prefs, flags,
                             out_path, out_path_size);
}