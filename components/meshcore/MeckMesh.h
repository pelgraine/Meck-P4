/*
 * P4Mesh.h — MeshCore BaseChatMesh subclass for T-Display P4
 *
 * Standalone mesh node (no BLE, no WiFi). Receives channel messages and
 * adverts, stores them in thread-safe ring buffers for LVGL display.
 *
 * Replaces the raw SX1262 polling loop with MeshCore's full protocol
 * stack: Dispatcher → Mesh → BaseChatMesh → P4Mesh callbacks → LVGL UI.
 *
 * Channel and prefs persistence via P4DataStore (NVS + SD card).
 */

#pragma once

#include "arduino_compat.h"
#include "meck.h"
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wclass-memaccess"
#include <helpers/BaseChatMesh.h>
#pragma GCC diagnostic pop
#include <helpers/AdvertDataHelpers.h>
#include <StaticPoolPacketManager.h>
#include <SimpleMeshTables.h>
#include "MeckDataStore.h"
#include "freertos/semphr.h"
#include "esp_heap_caps.h"
#include "mbedtls/sha256.h"
#include "mbedtls/base64.h"
#include "TransportKeyStore.h"
#include <strings.h>   // strcasecmp for case-insensitive name match in migrateChannelSecrets

// Debug Logs: rewrites printf -> meck_debug_log_printf so calls below
// land in the SD log file when Settings > Debug Logs > Start is active.
// See meck_log.h for the macro mechanism.
#include "meck_log.h"

// Forward decl for the deferred SD-save queue, defined in meck_app.cpp.
// Allows ring-write call sites in this header to enqueue without including
// target.h (which would pull P4SX1262Radio.h into hot paths). ring_idx is
// the position of the just-written message in the channel's ring; the
// drain uses it to write the resulting file_offset back to the same slot
// after an initial append, and to look up the current heard_count for any
// in-place rewrite triggered by a subsequent echo.
struct P4ChannelMessage;
extern "C" void meck_request_save_message(uint8_t channel_idx, int ring_idx,
                                           const P4ChannelMessage* msg);

// ---- ESP-IDF clock/RNG implementations ----

// ============================================================================
// P4MeshTables — flood-relay dedup with our-own-packet pass-through
// ----------------------------------------------------------------------------
// Mesh::sendFlood marks every packet it sends in _tables (see upstream
// Mesh.cpp), so that the upstream GRP_TXT receive path
//
//     } else if (!_tables->hasSeen(pkt)) {
//         // ... decrypt + dispatch onGroupDataRecv → onChannelMessageRecv
//
// skips re-broadcasts of our own packet. For repeaters this prevents
// re-forwarding loops. For a companion that wants to count "Heard N
// Repeats" by listening for flood relays of its own send, the upstream
// behaviour silently drops every echo before our isOurOwnEcho check
// ever runs, so heard_count stays at zero.
//
// P4MeshTables keeps a small ring of recent outgoing packet hashes. On
// hasSeen() we check the ring first:
//   - In "marking outgoing" mode (set by Meck around its own send call):
//     capture this packet's hash into the ring and return false WITHOUT
//     adding to the underlying SimpleMeshTables. The send-side caller
//     ignores the return value but the side effect (no marking) is what
//     matters.
//   - On any receive whose hash matches our outgoing ring: return false
//     WITHOUT touching the underlying table. Every distinct repeater
//     relay of our packet therefore reaches onChannelMessageRecv, and
//     isOurOwnEcho counts each one.
//   - Everything else: defer to SimpleMeshTables for normal dedup.
//
// Safe for companion / standalone builds that never forward packets
// (allowPacketForward returns false). Do NOT use on a repeater build —
// it would re-forward its own packets indefinitely.
// ============================================================================

// ============================================================================
// Repeater Admin protocol — over-the-mesh request types
// ----------------------------------------------------------------------------
// Mirrors the constants in upstream simple_repeater's MyMesh.cpp. These are
// the request-type bytes sent inside REQ packets via sendRequest() and
// matched inside the repeater's handleRequest() dispatcher. The repeater's
// reply prefixes the 4-byte response with the request's sender_timestamp
// (acting as a correlation tag), followed by a request-specific binary
// payload — for REQ_TYPE_GET_STATUS that's a 56-byte RepeaterStats struct,
// for REQ_TYPE_GET_TELEMETRY_DATA it's a CayenneLPP buffer, etc.
//
// FIRMWARE_VER_LEVEL is the protocol-capability byte the repeater returns
// in the login response (byte 12). Used by the UI to gate UI features that
// require newer repeater firmware (e.g. owner.info command requires >= 2).
// ============================================================================
#define REQ_TYPE_GET_STATUS         0x01
#define REQ_TYPE_KEEP_ALIVE         0x02
#define REQ_TYPE_GET_TELEMETRY_DATA 0x03
#define REQ_TYPE_GET_ACCESS_LIST    0x05
#define REQ_TYPE_GET_NEIGHBOURS     0x06
#define REQ_TYPE_GET_OWNER_INFO     0x07

// Login response byte 4: RESP_SERVER_LOGIN_OK (0) indicates success;
// any other value indicates failure. Mirrors upstream simple_repeater.
#define RESP_SERVER_LOGIN_OK        0

// ============================================================================
// Voice over LoRa — VE3 protocol magic bytes
// ============================================================================
#define VOICE_PKT_MAGIC     0x56  // 'V' — voice data packet (RAW_CUSTOM)
#define VOICE_FETCH_MAGIC   0x72  // 'r' — voice fetch request (RAW_CUSTOM)

// Voice over LoRa by flood (Nov 2026, same as Meck Watch's SX1280 builds).
// Every flood is scoped to MECK_VOICE_REGION, so only repeaters that list it
// carry voice. Channel: channel data (MECK_VOICE_DATA_TYPE, MeshCore's
// testing range FF00-FFFF) on the MECK_VOICE_CHANNEL hashtag channel.
// Contact: encrypted requests whose first byte is MECK_VOICE_REQ_TYPE
// (upstream request types run 0x00-0x09); the contact replies with a report.
#define MECK_VOICE_CHANNEL      "#voice"
#define MECK_VOICE_REGION       "voice"
#define MECK_VOICE_DATA_TYPE    0xFF56
#define MECK_VOICE_REQ_TYPE     0x56

// ============================================================================
// RepeaterStats — payload format for REQ_TYPE_GET_STATUS responses
// ----------------------------------------------------------------------------
// 56-byte struct verbatim from upstream simple_repeater's MyMesh.h. The
// repeater memcpy's this directly into bytes 4..59 of its reply (after the
// 4-byte tag prefix), so wire format must match exactly. The packed
// attribute defends against any padding the ESP32-P4 RISC-V toolchain
// might insert between the uint16_t / int16_t fields and the following
// uint32_t fields — without packed, a strict alignment pass could
// produce a 60-byte layout and the deserialisation would silently shift.
//
// sizeof(RepeaterStats) is asserted to be 56 at compile time in the
// Meck class implementation to catch any drift.
// ============================================================================
struct RepeaterStats {
    uint16_t batt_milli_volts;
    uint16_t curr_tx_queue_len;
    int16_t  noise_floor;
    int16_t  last_rssi;
    uint32_t n_packets_recv;
    uint32_t n_packets_sent;
    uint32_t total_air_time_secs;
    uint32_t total_up_time_secs;
    uint32_t n_sent_flood;
    uint32_t n_sent_direct;
    uint32_t n_recv_flood;
    uint32_t n_recv_direct;
    uint16_t err_events;
    int16_t  last_snr;   // multiplied by 4 — divide for actual dB
    uint16_t n_direct_dups;
    uint16_t n_flood_dups;
    uint32_t total_rx_air_time_secs;
    uint32_t n_recv_errors;
} __attribute__((packed));

static_assert(sizeof(RepeaterStats) == 56,
              "RepeaterStats wire format must be exactly 56 bytes — "
              "padding has been introduced somewhere");

class P4MeshTables : public SimpleMeshTables {
public:
    // Flag toggled around our own sendChannelMessage call. While true,
    // the next hasSeen() invocation is treated as the sendFlood marking
    // step for our outgoing packet.
    void beginMarkingOurOutgoing() { _marking_outgoing = true; }
    void endMarkingOurOutgoing()   { _marking_outgoing = false; }

    bool hasSeen(const mesh::Packet* pkt) override {
        uint8_t h[MAX_HASH_SIZE];
        pkt->calculatePacketHash(h);

        if (_marking_outgoing) {
            // Capture this packet hash so future re-broadcast arrivals
            // can be recognised and passed through.
            memcpy(_outgoing[_outgoing_idx], h, MAX_HASH_SIZE);
            _outgoing_idx = (_outgoing_idx + 1) % OUR_OUTGOING_RING;
            // Do NOT call SimpleMeshTables::hasSeen() — that would add
            // the hash to the upstream dedup table and re-introduce the
            // very filtering we're trying to bypass.
            return false;
        }

        // Receive path: if this incoming packet's hash matches one we
        // sent recently, let it through every time without ever
        // marking it seen, so subsequent repeater relays (each
        // delivering the same hash from a different angle) also fire
        // onChannelMessageRecv and get counted.
        for (int i = 0; i < OUR_OUTGOING_RING; i++) {
            if (memcmp(_outgoing[i], h, MAX_HASH_SIZE) == 0) {
                return false;
            }
        }

        return SimpleMeshTables::hasSeen(pkt);
    }

    // True if this packet is one of our own recent channel sends (the same
    // ring hasSeen() lets through for the "Heard N repeats" count). Client
    // repeat mode uses it so those echoes are counted but never forwarded:
    // hasSeen() returns false for them every time, so without this check a
    // node with repeat on would re-forward its own channel messages.
    bool isOurOutgoing(const mesh::Packet* pkt) const {
        uint8_t h[MAX_HASH_SIZE];
        pkt->calculatePacketHash(h);
        for (int i = 0; i < OUR_OUTGOING_RING; i++) {
            if (memcmp(_outgoing[i], h, MAX_HASH_SIZE) == 0) return true;
        }
        return false;
    }

private:
    static const int OUR_OUTGOING_RING = 8;
    uint8_t _outgoing[OUR_OUTGOING_RING][MAX_HASH_SIZE] = {{0}};
    int _outgoing_idx = 0;
    bool _marking_outgoing = false;
};

// Forward decl for begin/end markers exposed by meck_app.cpp so MeckMesh
// can flip P4MeshTables into "marking outgoing" mode around its own
// sendGroupMessage call without taking a direct dependency on the
// globally-instantiated tables.
extern "C" void meck_tables_begin_outgoing();
extern "C" void meck_tables_end_outgoing();
// P4MeshTables::isOurOutgoing() on the active tables (client repeat mode).
extern "C" bool meck_tables_is_our_outgoing(const mesh::Packet* pkt);

#if CONFIG_MECK_LORAFISH
// LoRaGotchi build (lorafish/): DX visit state, the #loragotchi-dx channel,
// and the pet's mesh events. The fish lock guards the pet and DX state,
// shared by meck_task (mesh events, DX visits) and the LVGL task (drawing).
#include "LoRaFishMesh.h"
#include "LoRagotchiChannel.h"
extern "C" void lorafish_lock(void);
extern "C" void lorafish_unlock(void);
extern "C" bool meck_lorafish_app_connected(void);
void loRaFishOnMessage();        // a text message arrived
void loRaFishOnContactAdvert();  // an advert from a contact was heard
void loRaFishOnAck();            // a DM this node sent was acknowledged
extern "C" void lorafish_note_dm(bool sender_is_favourite);   // bedtime quiet
void loRaFishOnControlData(const uint8_t* payload, int len);   // Range Check replies
#endif


class P4MillisecondClock : public mesh::MillisecondClock {
public:
    unsigned long getMillis() override { return millis(); }
};

// Keep the clock across resets (MeshCore PR #1896). The last known clock
// time is kept in RTC no-init memory, which survives software restarts,
// crashes and watchdog resets but not a power-on. Defined once in
// meck_app.cpp (next to g_rtc); P4RTCClock below writes it, and
// meck_app_init() reads it back after a reset. Valid only while the magic
// value matches.
extern uint32_t g_rtc_backup_time;
extern uint32_t g_rtc_backup_magic;
#define P4_RTC_BACKUP_MAGIC  0xAA55CC33

class P4RTCClock : public mesh::RTCClock {
    uint32_t base_time;
    uint64_t accumulator;
    unsigned long prev_millis;

    void saveBackup(uint32_t time) {
        if (time != g_rtc_backup_time || g_rtc_backup_magic != P4_RTC_BACKUP_MAGIC) {
            g_rtc_backup_time = time;
            g_rtc_backup_magic = P4_RTC_BACKUP_MAGIC;
        }
    }

    // Compile-time fallback epoch. Used as the boot-time clock value
    // until something more authoritative (advert, GPS, or explicit
    // setCurrentTime) overrides it. This way pre-sync timestamps fall
    // close to "now" rather than at a baked-in 2025 date that ages out
    // over time. Recomputes automatically every flash; no manual
    // maintenance needed.
    //
    // Two sources, in priority order:
    //   1. MECK_BUILD_EPOCH (preferred) — UTC epoch injected at build
    //      time by CMakeLists.txt via `string(TIMESTAMP ... %s UTC)`.
    //      This is the only way to get a true UTC value at build time;
    //      __DATE__ / __TIME__ are LOCAL time on the build machine, so
    //      relying on them alone leaves the device displaying
    //      local_time + utc_offset, off by the build machine's offset.
    //   2. __DATE__ / __TIME__ parse — fallback if MECK_BUILD_EPOCH is
    //      not defined (e.g. the CMakeLists snippet wasn't applied).
    //      The result is treated as UTC even though it's really local,
    //      which on a +10 build machine displays 10 hours late.
    //
    // __DATE__ is "Mmm dd yyyy" (11 chars + NUL), __TIME__ is "hh:mm:ss".
    // The parser is constexpr-friendly but kept as a static helper for
    // clarity rather than constexpr-correctness; the resulting epoch is
    // computed once in the constructor and stored.
    //
    // Public so other code (e.g. the sync threshold in onAdvertRecv,
    // and isClockSynced below) can derive expressions like
    // "build epoch minus 7 days" without duplicating the macro/fallback
    // logic.
public:
    static uint32_t compileTimeEpoch() {
#ifdef MECK_BUILD_EPOCH
        return (uint32_t)MECK_BUILD_EPOCH;
#else
        const char* d = __DATE__;
        const char* t = __TIME__;
        int year = (d[7] - '0') * 1000 + (d[8] - '0') * 100
                 + (d[9] - '0') * 10   + (d[10] - '0');
        const char* months = "JanFebMarAprMayJunJulAugSepOctNovDec";
        int month = 0;
        for (int i = 0; i < 12; i++) {
            if (d[0] == months[i*3] && d[1] == months[i*3+1] && d[2] == months[i*3+2]) {
                month = i; break;
            }
        }
        int day = (d[4] == ' ' ? 0 : (d[4] - '0') * 10) + (d[5] - '0');
        int hour = (t[0] - '0') * 10 + (t[1] - '0');
        int minute = (t[3] - '0') * 10 + (t[4] - '0');
        int second = (t[6] - '0') * 10 + (t[7] - '0');

        // Days-since-epoch using Howard Hinnant's date algorithm
        // (https://howardhinnant.github.io/date_algorithms.html). Treats
        // year/month/day as a date in the proleptic Gregorian calendar and
        // returns days since 1970-01-01. Works for all years we'll see.
        int y = year - (month < 2 ? 1 : 0);
        int m = month + 1;  // algorithm wants 1-indexed
        int era = (y >= 0 ? y : y - 399) / 400;
        unsigned yoe = (unsigned)(y - era * 400);
        unsigned doy = (153 * (m > 2 ? m - 3 : m + 9) + 2) / 5 + day - 1;
        unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
        long days_since_epoch = (long)era * 146097 + (long)doe - 719468;

        return (uint32_t)(days_since_epoch * 86400 + hour * 3600 + minute * 60 + second);
#endif
    }

    P4RTCClock() : RTCClock() {
        base_time = compileTimeEpoch();
        accumulator = 0;
        prev_millis = millis();
    }
    uint32_t getCurrentTime() override { return base_time + (uint32_t)(accumulator / 1000); }
    void setCurrentTime(uint32_t time) override {
        base_time = time;
        accumulator = 0;
        prev_millis = millis();
        saveBackup(time);
    }
    void tick() override {
        unsigned long now = millis();
        accumulator += (now - prev_millis);
        prev_millis = now;
        saveBackup(getCurrentTime());
    }
};

class P4RNG : public mesh::RNG {
public:
    void random(uint8_t* dest, size_t sz) override {
        for (size_t i = 0; i < sz; i += 4) {
            uint32_t r = esp_random();
            size_t n = (sz - i < 4) ? (sz - i) : 4;
            memcpy(dest + i, &r, n);
        }
    }
};

// ---- Channel message ring buffer ----

#define P4_MSG_PER_CHANNEL  500
#define P4_MSG_TEXT_LEN      300

struct P4ChannelMessage {
    char text[P4_MSG_TEXT_LEN];   // "sender: message"
    uint32_t timestamp;
    uint8_t channel_idx;
    uint8_t path_len;
    // heard_count: for our own outgoing messages, the number of flood-echo
    // copies we've heard come back through the mesh. Each distinct repeater
    // that re-broadcasts our packet causes onChannelMessageRecv to fire on
    // the isOurOwnEcho path and bump this counter. UI uses it to display a
    // "✓ Heard by N" indicator on sent bubbles — the same affordance the
    // MeshCore mobile app shows as "Heard N Repeats". For received bubbles
    // this stays 0 (the field is meaningful only for our own sends).
    // Persisted to disk in schema v2 onward so a "Heard 3 Repeats" footer
    // survives a reboot.
    uint8_t heard_count;
    bool valid;
    // file_offset: byte offset of this record within its channel's ch_<idx>.bin
    // file. Zero means "not yet persisted" (initial save still pending or this
    // message predates persistence). Once non-zero, future state changes
    // (e.g. heard_count increment) rewrite the record in-place at this offset
    // rather than appending a duplicate. In-memory only — not part of the
    // on-disk record, recomputed at load time from file position.
    uint32_t file_offset;

    // ---- Path view data (in-memory only, not persisted) ----
    // Incoming messages: repeater hashes from the packet's path field.
    // Up to 16 hops x 3 bytes each = 48 bytes max.
    uint8_t msg_path_hash_size;       // 1, 2 or 3 bytes per hop (0 = not captured)
    uint8_t msg_path_hash_count;      // number of hops stored (<=16)
    uint8_t msg_path_hashes[48];      // repeater pub_key prefix hashes

    // Outgoing messages: first-hop hash from each distinct echo packet.
    // Each echo that bounces back carries a path whose first entry is the
    // repeater nearest to us that forwarded our packet. Up to 8 captured
    // (8 x 3 bytes = 24 bytes max).
    uint8_t echo_hash_size;           // 1, 2 or 3 (matches getPathHashSize)
    uint8_t echo_hash_count;          // distinct echo sources captured (<=8)
    uint8_t echo_hashes[24];          // first-hop hash from each echo
    // Region scope marker for display (session only, never persisted; see
    // Meck::resolveScopeMarker for the encoding). 0 = no scope information.
    uint8_t scope_idx;
};

// ---- On-disk format for channel message persistence ----
//
// File path: /sdcard/meshcore/messages/ch_<idx>.bin (one per channel)
//
// Schema v1: timestamp / channel / path_len / text / valid, with reserved
//            bytes for SNR, hop path, DM peer hash, heard_count.
// Schema v2: adds heard_count (1 byte stolen from the path[] reserved
//            region). Layout is byte-compatible with v1 because v1 always
//            wrote zero to the stolen byte, so a v2 reader interprets v1
//            records as v2 records with heard_count=0 (semantically correct
//            — pre-v2 records simply never had echo counts persisted).
//            Migration is a header version bump, no record data movement.
//
// Magic 'MCMS' (Meck Channel Message Store) — distinct from upstream Meck's
// 'MCHS' since the storage strategy differs (per-channel vs single file).

#define P4_MSG_FILE_MAGIC           0x4D434D53U  // 'MCMS' little-endian
#define P4_MSG_FILE_VERSION         2
#define P4_MSG_FILE_VERSION_MIN     1  // oldest accepted on load (in-place upgraded on first write)

// DM persistence shares the P4MsgFileRecord layout (320 bytes per
// record, dm_peer_hash + channel_idx=0xFF fields populated) but lives
// in /sdcard/meshcore/dms.bin under a distinct magic so the two stores
// can be told apart on disk.
//
// Flags layout (v2):
//   bit 0 = valid
//   bit 1 = is_outgoing  (v2+ only; v1 implicitly received)
//   bit 2 = is_acked     (v2+ only; meaningful only when is_outgoing=1)
//   bits 3-7 = reserved (zero)
//
// v2 records outgoing DMs alongside received ones. Status of outgoing
// DMs ("Delivered" vs "Sent") is rebuilt across reboot from the
// is_acked bit. No migration from v1: on schema mismatch the file is
// renamed to .bak (handled by the data store) — losing any v1 DM
// history was the deliberate choice for v0.3.4.
#define P4_DM_FILE_MAGIC            0x4D43444DU  // 'MCDM' little-endian
#define P4_DM_FILE_VERSION          2

// Flag bit positions for DM records. Channel records use only bit 0
// (valid); DMs additionally use bits 1 and 2.
#define P4_DM_FLAG_VALID        0x01
#define P4_DM_FLAG_OUTGOING     0x02
#define P4_DM_FLAG_ACKED        0x04

struct __attribute__((packed)) P4MsgFileRecord {
    uint32_t timestamp;
    uint32_t dm_peer_hash;       // reserved (0) — DM persistence pending
    uint8_t  channel_idx;
    uint8_t  path_len;
    int8_t   snr_x4;             // reserved (0) — bumped to v3 when wired
    uint8_t  flags;              // bit 0 = valid; rest reserved
    uint8_t  heard_count;        // v2: flood-echo count for our own sends
    uint8_t  path[7];            // reserved zeros — hop hashes pending (was [8] in v1)
    char     text[P4_MSG_TEXT_LEN];
};
// Total: 4 + 4 + 1 + 1 + 1 + 1 + 1 + 7 + 300 = 320 bytes (identical to v1)
static_assert(sizeof(P4MsgFileRecord) == 320, "P4MsgFileRecord size must stay 320 bytes for v1 compatibility");

// ---- Room post persistence schema (Piece B) ----
//
// Posts pushed from a room server via TXT_TYPE_SIGNED_PLAIN. Distinct
// magic + file from dms.bin so the two stores don't get mixed on disk.
// room_pub_key_prefix is the demux key (first 4 bytes of room contact's
// pub_key); sender_prefix is the original author's prefix passed by the
// signed-message protocol for attribution.
#define P4_POST_FILE_MAGIC          0x4D435053U  // 'MCPS' little-endian
#define P4_POST_FILE_VERSION        1

#define P4_POST_FLAG_VALID          0x01

#define P4_POST_TEXT_LEN  160   // covers MyMesh's MAX_POST_TEXT_LEN (151) with headroom

struct __attribute__((packed)) P4PostFileRecord {
    uint32_t timestamp;                     // post's original timestamp (sender's RTC)
    uint8_t  room_pub_key_prefix[4];        // demux key: first 4 bytes of room contact's pub_key
    uint8_t  sender_prefix[4];              // original author's pub_key prefix
    uint8_t  flags;                         // bit 0 = valid; rest reserved
    uint8_t  path_len;                      // 0xFF direct, else hop count
    int8_t   snr_x4;                        // SNR x 4 of the push packet
    uint8_t  reserved;                      // pad; future use
    char     text[P4_POST_TEXT_LEN];
};
// Total: 4 + 4 + 4 + 1 + 1 + 1 + 1 + 160 = 176 bytes
static_assert(sizeof(P4PostFileRecord) == 176, "P4PostFileRecord size must stay 176 bytes");

// ---- Recent heard ring buffer ----

#define P4_RECENT_HEARD_SIZE  16

struct P4RecentHeard {
    char name[32];
    uint8_t pub_key_prefix[4];
    // Full 32-byte Ed25519 public key. Required to build a ContactInfo
    // capable of crypto (the shared-secret cache, encrypted DMs, etc.).
    // pub_key_prefix is kept around for backward compatibility with
    // existing UI sites that only render a 2-byte short ID; new code
    // (Discover screen, contact-add-from-heard) reads pub_key instead.
    uint8_t pub_key[32];
    float rssi;
    float snr;
    uint8_t path_len;
    uint32_t timestamp;
    uint8_t adv_type;
    bool valid;
};

// Advert path cache — stores the inbound path (hashes) from the most
// recent advert of each node, so the companion app can look them up via
// CMD_GET_ADVERT_PATH (42) and display route details.
#define P4_ADVERT_PATH_TABLE_SIZE  32
struct P4AdvertPath {
    uint8_t  pubkey_prefix[7];
    uint8_t  path_len;
    char     name[32];
    uint32_t recv_timestamp;
    uint8_t  path[MAX_PATH_SIZE];
};

// ---- Active Discovery ----
//
// Discovery is an active scan, not a passive list-of-cached-adverts. The
// model (per MeshCore issue #1027 and the "enhanced zero-hop neighbour
// discovery" roadmap item, marked done upstream):
//
//   1. We transmit a zero-hop self-advert.
//   2. Repeaters / chat nodes within radio range that have zero-hop
//      response enabled (set advert.interval > 0 on a repeater) reply
//      with their own zero-hop advert.
//   3. Any other adverts that happen to land in the scan window are
//      also captured.
//   4. After the window closes (P4_DISCOVERY_WINDOW_MS), the list
//      freezes until the next manual scan.
//
// Stored separately from _recent[] so a scan doesn't perturb the
// general heard-list, and so cached entries (carried over from
// _recent[] at scan start) can be visually distinguished from
// freshly-heard zero-hop responses:
//   snr_x4 != 0  →  heard during this scan, snr reading is real
//   snr_x4 == 0  →  pre-seeded from _recent[] cache, show hop count
//
// The DiscoveredNode shape is informed by the T-Deck Pro firmware's
// DiscoveryScreen.h (uploaded reference) but flattened — our P4 LVGL
// renderer reads fields directly rather than going via a ContactInfo
// nested struct.

#define P4_DISCOVERED_SIZE       32
#define P4_DISCOVERY_WINDOW_MS   30000   // 30s scan window

struct DiscoveredNode {
    bool valid;
    char name[32];
    uint8_t pub_key[32];
    uint8_t adv_type;        // 1=chat, 2=repeater, 3=room, 4=sensor
    int8_t  snr_x4;          // SNR × 4. 0 = pre-seeded cache, not heard live.
    uint8_t path_len;        // For cached/flood entries; 0 for zero-hop.
    uint32_t heard_ms;       // millis() at most-recent capture in this scan
    bool already_in_contacts;
};

// ---- Channel invite received via DM ----
// Stored in RAM until accepted/dismissed by the user in the Channels
// settings screen. Same shape as the companion_radio reference (commit
// 4cc15f7) but adapted for the P4 pending-ring model.
#define MAX_PENDING_INVITES   8
#define MECK_CH_PREFIX        "[MECK:CH]"
#define MECK_CH_PREFIX_LEN    9

struct PendingChannelInvite {
    char    name[32];       // channel name
    uint8_t secret[16];     // channel secret (CIPHER_KEY_SIZE bytes)
    char    senderName[32]; // who shared it
    bool    active;         // is this slot in use
};

// Rx Log -- on-device packet sniffer ring (Settings > Experimental Features >
// Rx Log), ported from Meck. logRx() captures every received packet (including
// foreign relays, since it fires pre-filter) into header fields; for
// decryptable channel messages the decoded "name: msg" text and channel name
// are attached by onChannelMessageRecv(), matched on packet hash. RAM only,
// lost on reboot.
#define P4_RXLOG_SIZE        100
#define P4_RXLOG_TEXT_LEN    64
#define P4_RXLOG_CHNAME_LEN  16

struct P4RxLogEntry {
    uint32_t timestamp;                          // RTC at receive (UTC epoch)
    uint8_t  header;                             // route type + payload type + ver (Packet::header)
    uint8_t  path_len;                           // hop count (low 6 bits) + bytes-per-hop mode (high 2)
    uint16_t size;                               // wire length (getRawLength)
    int8_t   snr;                                // SNR x4 (snr / 4.0 = dB)
    uint8_t  payload0;                           // first payload byte: channel hash, or dest hash (addressed)
    uint8_t  payload1;                           // second payload byte: src hash (addressed types only)
    uint8_t  hash[MAX_HASH_SIZE];                // packet hash
    uint8_t  path[MAX_PATH_SIZE];                // hop hashes (layout per path_len)
    char     channel_name[P4_RXLOG_CHNAME_LEN];  // channel name; empty if undecoded
    char     text[P4_RXLOG_TEXT_LEN];            // decoded "name: msg"; empty if undecoded
};

#if MECK_BLE_GARMIN
// Sent-message tracking for the Garmin watch's "Heard by" (CMD 0x72), ported
// from Meck's SentMsgTrack: the first bytes of each channel packet we flood
// are kept as a fingerprint, and every flood packet received with the same
// fingerprint is a repeater's echo of it. Only the first hop of each echo is
// recorded (the repeater that heard us directly), once per repeater.
#define P4_SENT_TRACK_SIZE        4
#define P4_SENT_FINGERPRINT_SIZE  12
#define P4_SENT_TRACK_EXPIRY_MS   600000   // keep heard-by viewable for 10 minutes
#define P4_SENT_ECHO_MAX          8        // distinct "heard by" repeaters stored per send

struct P4SentTrack {
    uint8_t fingerprint[P4_SENT_FINGERPRINT_SIZE];
    uint8_t repeat_count;
    unsigned long sent_millis;
    bool active;
    uint8_t echo_bph;                          // bytes-per-hop of stored hashes (1 or 2)
    uint8_t echo_count;                        // distinct repeaters recorded (<= P4_SENT_ECHO_MAX)
    uint8_t echo_hash[P4_SENT_ECHO_MAX * 2];   // first-hop hash of each source
    int8_t  echo_snr[P4_SENT_ECHO_MAX];        // SNR (quarter-dB) heard from each source
};
#endif

// ============================================================
// P4Mesh — standalone mesh for T-Display P4
// ============================================================

class Meck : public BaseChatMesh {
public:
    Meck(mesh::Radio& radio, P4RNG& rng, P4RTCClock& rtc, SimpleMeshTables& tables)
        : BaseChatMesh(radio, *new P4MillisecondClock(), rng, rtc,
                        *new StaticPoolPacketManager(16), tables),
          _rtc_ref(rtc), _store(nullptr), _prefs(nullptr)
    {
        // Per-channel message rings, each P4_MSG_PER_CHANNEL entries in PSRAM.
        // 20 channels × 500 msgs × 392 bytes ≈ 3.7 MB total (40 channels used
        // ≈ 7.5 MB, which left too little PSRAM for map tiles).
        size_t per_ring = P4_MSG_PER_CHANNEL * sizeof(P4ChannelMessage);
        for (int i = 0; i < MAX_GROUP_CHANNELS; i++) {
            _msgs_ch[i] = (P4ChannelMessage*)heap_caps_malloc(per_ring, MALLOC_CAP_SPIRAM);
            if (_msgs_ch[i]) {
                memset(_msgs_ch[i], 0, per_ring);
            } else {
                printf("Meck: PSRAM alloc FAILED for channel %d ring (%zu bytes)\n",
                       i, per_ring);
            }
            _msg_count_ch[i]  = 0;
            _msg_newest_ch[i] = -1;
        }
        printf("Meck: allocated %d channel msg rings × %d entries (%zu KB total)\n",
               MAX_GROUP_CHANNELS, P4_MSG_PER_CHANNEL,
               (size_t)(MAX_GROUP_CHANNELS * per_ring) / 1024);

        memset((void*)_msg_unread_ch, 0, sizeof(_msg_unread_ch));
        _msg_dirty = false;

        _recent_count = 0;
        _recent_newest = -1;
        _recent_dirty = false;
        memset(_recent, 0, sizeof(_recent));
        memset(_advert_paths, 0, sizeof(_advert_paths));

        _discovered_count = 0;
        _discovery_active = false;
        _discovery_start_ms = 0;
        _discovery_tag = 0;
        _discovery_dirty = false;
        memset(_discovered, 0, sizeof(_discovered));

        _contacts_save_pending = false;
        _contacts_save_at = 0;

        _mutex = xSemaphoreCreateMutex();

        // Rx Log ring (PSRAM) and its own lock: logRx() writes on meck_task,
        // the Rx Log screen reads on the LVGL task.
        _rxlog = (P4RxLogEntry*)heap_caps_calloc(P4_RXLOG_SIZE, sizeof(P4RxLogEntry),
                                                 MALLOC_CAP_SPIRAM);
        _rxlog_head = 0;
        _rxlog_count = 0;
        _rxlog_seq = 0;
        _rxlog_mutex = xSemaphoreCreateMutex();
    }

    // ---- Rx Log (Settings > Experimental Features > Rx Log) ----

    // Changes whenever the ring changes (new packet, or decoded text attached).
    uint32_t getRxLogSeq() const { return _rxlog_seq; }

    // Copy up to max entries into out, newest first. Returns the number copied.
    int copyRxLogNewestFirst(P4RxLogEntry* out, int max) {
        if (_rxlog == nullptr || out == nullptr || max <= 0) return 0;
        xSemaphoreTake(_rxlog_mutex, portMAX_DELAY);
        int n = (_rxlog_count < max) ? _rxlog_count : max;
        for (int d = 0; d < n; d++) {
            out[d] = _rxlog[(_rxlog_head - 1 - d + 2 * P4_RXLOG_SIZE) % P4_RXLOG_SIZE];
        }
        xSemaphoreGive(_rxlog_mutex);
        return n;
    }

    // ---- Initialization ----

    void begin(P4DataStore& store, P4NodePrefs& prefs) {
        _store = &store;
        _prefs = &prefs;

        initContacts();

        if (!store.loadIdentity(self_id)) {
            printf("Meck: generating new identity...\n");
            P4RNG rng;
            self_id = mesh::LocalIdentity(&rng);
            int retries = 0;
            while (retries < 10 && (self_id.pub_key[0] == 0x00 || self_id.pub_key[0] == 0xFF)) {
                self_id = mesh::LocalIdentity(&rng);
                retries++;
            }
            store.saveIdentity(self_id);
        }

        Mesh::begin();

        // Load channels from NVS/SD — fall back to defaults if nothing stored
        if (!loadChannels()) {
            setupDefaultChannels();
            saveChannels();  // persist defaults so they load next time
        }

        // Self-healing migration for any channel records carrying the old
        // hash-of-name secret for Public (which broke decryption against the
        // canonical network secret). Runs every boot, no-op if already
        // correct, no NVS schema bump so custom channels survive.
        migrateChannelSecrets();

#if CONFIG_MECK_LORAFISH
        // LoRaGotchi: join #loragotchi-dx in a vacant slot if it isn't
        // already on the device; saved channels are never replaced
        // (LoRagotchi-DX MyMesh::begin).
        {
            const auto channelResult = LoRagotchiChannel::ensureJoined(*this);
            LoRagotchiChannel::startupResult = channelResult;
            if (channelResult == LoRagotchiChannel::Result::Added) saveChannels();
            printf("Meck: LoRagotchi hashtag channel: %u\n", unsigned(channelResult));
        }
#endif

        // Load contacts from NVS
        loadContactsFromStore();

        // Load channel message history from SD (per-channel ring tail)
        loadMessagesFromStore();

        printf("Meck: ready — %02X%02X%02X%02X, name='%s'\n",
               self_id.pub_key[0], self_id.pub_key[1],
               self_id.pub_key[2], self_id.pub_key[3],
               _prefs->node_name);
    }

    // ---- Main loop (call frequently from mesh task) ----

    void loop() {
        _rtc_ref.tick();
        BaseChatMesh::loop();
#if CONFIG_MECK_LORAFISH
        lorafish_lock();
        serviceLoRaFishVisit();
        serviceLoRaFishGuestReturn();
        serviceLoRaFishArrival();
        lorafish_unlock();
#endif

        // Lazy contact save — 3s delay to batch rapid changes
        if (_contacts_save_pending && millis() >= _contacts_save_at) {
            _contacts_save_pending = false;
            saveContactsToStore();
        }

        // Periodic retry of the SD-backup of the device identity. Runs
        // every 5 seconds while pending. The data store's ensureIdentity-
        // OnSD() is cheap: a flag check + (when due) an SD-mount probe.
        // Once the backup succeeds, the flag clears and subsequent calls
        // are a single bool test. Handles two scenarios:
        //   1. SD wasn't mounted when loadIdentity ran during begin().
        //   2. SD card was inserted after boot.
        // Both end with the identity safely mirrored to SD before any
        // future reflash could orphan the NVS-only copy.
        if (_store) {
            unsigned long now = millis();
            if (now - _last_identity_sd_check >= 5000) {
                _last_identity_sd_check = now;
                _store->ensureIdentityOnSD();
            }
        }

        // Active discovery auto-stop. We don't actually need to do
        // anything on timeout — isDiscoveryActive() is computed from
        // (now - _discovery_start_ms) so it'll start returning false
        // automatically. We just flip the flag once and mark dirty so
        // the UI redraws its header ("Scanning..." → "Scan done").
        if (_discovery_active) {
            unsigned long now = millis();
            if (now - _discovery_start_ms >= P4_DISCOVERY_WINDOW_MS) {
                _discovery_active = false;
                _discovery_dirty = true;
                printf("Meck: discovery window closed — %d nodes found\n",
                       _discovered_count);
            }
        }
    }

    // ---- Send a message on a channel (with local echo) ----

    bool sendChannelMessage(uint8_t channel_idx, const char* text) {
        ChannelDetails ch;
        if (!getChannel(channel_idx, ch)) return false;
        uint32_t ts = _rtc_ref.getCurrentTime();

        // Flip P4MeshTables into "marking outgoing" mode for the duration
        // of the send. The Mesh layer's sendFlood will call hasSeen() on
        // the just-created packet to mark it; our override captures the
        // packet hash for echo-recognition without adding to the seen
        // table. The marker is cleared as soon as sendGroupMessage
        // returns so unrelated background packet processing reverts to
        // normal dedup.
        meck_tables_begin_outgoing();
        bool ok = sendGroupMessage(ts, ch.channel, _prefs->node_name, text, strlen(text));
        meck_tables_end_outgoing();
        if (ok) {
            // Mark this (timestamp, channel) so flood-relayed copies of our
            // own packet that bounce back via the mesh don't get re-stashed
            // by onChannelMessageRecv as fresh incoming messages.
            _recent_outgoing_ts[_recent_outgoing_idx] = ts;
            _recent_outgoing_ch[_recent_outgoing_idx] = channel_idx;
            _recent_outgoing_idx = (_recent_outgoing_idx + 1) % RECENT_OUTGOING_RING;

            // Suppress local echo for picture chunk messages [PD:...].
            // The sender gets a single [PIC:path] injected when all chunks
            // are done, not 8 lines of base64.
            if (strncmp(text, "[PD:", 4) == 0) {
                return true;
            }

            // Local echo — add to message history so it shows on screen
            char echo[P4_MSG_TEXT_LEN];
            snprintf(echo, sizeof(echo), "%s: %s", _prefs->node_name, text);

            xSemaphoreTake(_mutex, portMAX_DELAY);
            P4ChannelMessage* ring = (channel_idx < MAX_GROUP_CHANNELS)
                                       ? _msgs_ch[channel_idx] : nullptr;
            P4ChannelMessage saved_copy;
            int wrote_idx = -1;
            if (ring) {
                _msg_newest_ch[channel_idx] = (_msg_newest_ch[channel_idx] + 1) % P4_MSG_PER_CHANNEL;
                P4ChannelMessage& m = ring[_msg_newest_ch[channel_idx]];
                m.timestamp = ts;
                m.channel_idx = channel_idx;
                m.path_len = 0;  // local
                m.heard_count = 0;  // no echoes yet — increments as repeaters re-flood
                m.valid = true;
                m.file_offset = 0;  // not yet persisted — queue drain sets this after append
                // Path view: outgoing messages start clean; echo handler
                // populates echo_hashes as repeaters re-flood our packet.
                m.msg_path_hash_size = 0;
                m.msg_path_hash_count = 0;
                m.echo_hash_size = 0;
                m.echo_hash_count = 0;
                m.scope_idx = scopeMarkerForSend(channel_idx);  // the scope this send goes out under
                strncpy(m.text, echo, P4_MSG_TEXT_LEN - 1);
                m.text[P4_MSG_TEXT_LEN - 1] = '\0';
                if (_msg_count_ch[channel_idx] < P4_MSG_PER_CHANNEL) _msg_count_ch[channel_idx]++;
                _msg_dirty = true;
                saved_copy = m;
                wrote_idx = _msg_newest_ch[channel_idx];
            }
            xSemaphoreGive(_mutex);

            // Queue the SD save outside the mutex (deferred to meck_task).
            // ring_idx lets the drain write file_offset back to this exact
            // slot once the initial append returns its position on disk.
            if (wrote_idx >= 0) {
                meck_request_save_message(channel_idx, wrote_idx, &saved_copy);
            }
        }
        return ok;
    }

    // =====================================================================
    // Direct message send — encrypted to a single contact
    // ---------------------------------------------------------------------
    // Matches upstream MyMesh::uiSendDirectMessage in protocol behaviour but
    // doesn't do any UI bookkeeping itself — local-echo, conversation ring
    // writes, and unread tracking live in the UI layer because DMs on Meck-P4
    // are presented per-contact rather than per-channel-slot. Returns true if
    // the packet was queued for transmission (flood OR direct route); the UI
    // is then responsible for showing an outgoing bubble. ACK confirmation
    // is reported separately via the expected_ack_table — see processAck()
    // and getDMSendStatus() (piece 5).
    //
    // On success, the caller can read the resulting expected_ack via the
    // optional out parameter so the UI can correlate the outgoing bubble
    // with a later "delivered" event.
    //
    // NOTE on threading: callers from the LVGL task must NOT call this
    // directly — it sits on the radio path. Use meck_request_send_dm()
    // (in target.h / meck_app.cpp, piece 2) which queues a deferred send
    // and lets meck_task drain it without SPI contention.
    bool sendDirectMessage(int contact_idx, const char* text,
                           uint32_t* out_expected_ack = nullptr) {
        if (!text) return false;
        if (contact_idx < 0) return false;

        ContactInfo contact;
        if (!getContactByIdx((uint32_t)contact_idx, contact)) {
            printf("Meck: sendDM idx %d not found\n", contact_idx);
            return false;
        }

        // Re-lookup by pub_key so we get the *live* contact slot (the one
        // whose out_path / out_path_len / last_advert_timestamp will be
        // mutated by the send machinery), not a copy. Upstream MyMesh
        // does the same dance for the same reason.
        ContactInfo* recipient = lookupContactByPubKey(contact.id.pub_key, PUB_KEY_SIZE);
        if (!recipient) {
            printf("Meck: sendDM pub_key lookup failed for idx %d\n", contact_idx);
            return false;
        }

        uint32_t timestamp = getRTCClock()->getCurrentTimeUnique();
        uint32_t expected_ack = 0;
        uint32_t est_timeout = 0;
        int result = sendMessage(*recipient, timestamp, 0, text,
                                 expected_ack, est_timeout);

        if (result == MSG_SEND_FAILED) {
            printf("Meck: sendDM to %s FAILED\n", recipient->name);
            return false;
        }

        // Track expected ACK for delivery confirmation. Direct port of
        // upstream MyMesh's circular ack table. processAck() walks this
        // table on incoming ACKs and matches by expected_ack value.
        // The table is parsed but not yet wired to UI status — that's
        // piece 5.
        if (expected_ack) {
            _expected_ack_table[_next_ack_idx].msg_sent_millis = millis();
            _expected_ack_table[_next_ack_idx].expected_ack    = expected_ack;
            _expected_ack_table[_next_ack_idx].contact         = recipient;
            _expected_ack_table[_next_ack_idx].est_timeout_ms  = est_timeout;
            _expected_ack_table[_next_ack_idx].acked           = false;
            _next_ack_idx = (_next_ack_idx + 1) % EXPECTED_ACK_TABLE_SIZE;
        }

        if (out_expected_ack) *out_expected_ack = expected_ack;

        printf("Meck: sendDM to %s (%s), ack=0x%08X timeout=%ums\n",
               recipient->name,
               result == MSG_SEND_SENT_FLOOD ? "flood" : "direct",
               (unsigned)expected_ack, (unsigned)est_timeout);
        return true;
    }

    // =====================================================================
    // Pending DM receive ring — drained by UI thread
    // ---------------------------------------------------------------------
    // The onMessageRecv callback runs on meck_task and must not block on
    // LVGL or SD writes, so it stashes received DMs into a ring. The UI
    // thread calls drainPendingDMs() on a regular timer and dispatches
    // each entry to the per-contact conversation view + inbox unread
    // tracking. Read entries are removed in FIFO order.
    //
    // Ring size 8: at expected DM rates (~one per several seconds in busy
    // conditions) this is several seconds of buffering. Overflow drops
    // oldest unread, which is preferable to silently corrupting newer
    // messages — the user is more likely to notice "I never got that one"
    // than "I got two and then nothing".
    // =====================================================================
    static constexpr int P4_PENDING_DM_RING = 8;

    struct PendingDMRecv {
        bool     valid;
        uint32_t sender_timestamp;
        uint32_t recv_millis;
        uint8_t  path_len;
        int8_t   snr_x4;
        uint8_t  from_pub_key[PUB_KEY_SIZE];
        char     from_name[32];
        char     text[160];
    };

    // Pop the oldest pending DM into `out`. Returns true if one was
    // available; false if the ring is empty. Thread-safe; the LVGL task
    // calls this on a timer and the meck_task fills via onMessageRecv.
    bool drainPendingDM(PendingDMRecv& out) {
        xSemaphoreTake(_mutex, portMAX_DELAY);
        bool ok = false;
        if (_pending_dm_count > 0) {
            out = _pending_dm_recv[_pending_dm_tail];
            _pending_dm_recv[_pending_dm_tail].valid = false;
            _pending_dm_tail = (_pending_dm_tail + 1) % P4_PENDING_DM_RING;
            _pending_dm_count--;
#if MECK_BLE_ENABLED
            _dm_seq_out = _dm_seq_out + 1;
#endif
            ok = true;
        }
        xSemaphoreGive(_mutex);
        return ok;
    }

#if MECK_BLE_ENABLED
    // DM sequence counters for marking DMs read once the BLE app has them.
    // In: every DM put into the pending ring (onMessageRecv, meck_task),
    // which also queues it for the app. Out: every DM taken out again,
    // drained by the UI task or dropped when the ring was full. When the
    // app has collected every waiting message, all DMs up to the In count
    // have reached it; once Out equals that count, every DM in the rings
    // is one the app has.
    uint32_t getDMSeqIn()  const { return _dm_seq_in; }
    uint32_t getDMSeqOut() const { return _dm_seq_out; }
#endif

    // =====================================================================
    // Pending received room posts ring (Piece B)
    // ---------------------------------------------------------------------
    // Mirror of the DM pending ring. onSignedMessageRecv runs on
    // meck_task and stashes incoming room posts here; the LVGL task
    // drains via drainPendingPost() and dispatches to per-room rings +
    // SD persistence. Same ring depth as DMs (8) — room post arrival
    // bursts after a login average around 32 over several seconds, well
    // within the drain rate.
    // =====================================================================
    static constexpr int P4_PENDING_POST_RING = 8;

    struct PendingPostRecv {
        bool     valid;
        uint32_t sender_timestamp;
        uint32_t recv_millis;
        uint8_t  path_len;
        int8_t   snr_x4;
        uint8_t  room_pub_key[PUB_KEY_SIZE];   // pub_key of the room contact that pushed the post
        char     room_name[32];                // room contact display name (for logging)
        uint8_t  sender_prefix[4];             // original author's pub_key prefix
        char     text[P4_POST_TEXT_LEN];
    };

    // Pop the oldest pending post into `out`. Same threading model as
    // drainPendingDM — LVGL task drains, meck_task fills.
    bool drainPendingPost(PendingPostRecv& out) {
        xSemaphoreTake(_mutex, portMAX_DELAY);
        bool ok = false;
        if (_pending_post_count > 0) {
            out = _pending_post_recv[_pending_post_tail];
            _pending_post_recv[_pending_post_tail].valid = false;
            _pending_post_tail = (_pending_post_tail + 1) % P4_PENDING_POST_RING;
            _pending_post_count--;
            ok = true;
        }
        xSemaphoreGive(_mutex);
        return ok;
    }

    // =====================================================================
    // Voice over LoRa — pending envelope and raw packet rings
    // ---------------------------------------------------------------------
    // VE3 envelope DMs (session metadata) arrive via onMessageRecv and
    // are stashed here. Raw 0x56 voice data packets arrive via
    // onRawDataRecv. Both are drained by the LVGL task, which feeds
    // them to MeckVoice for session reassembly and Codec2 decode.
    // =====================================================================

    static constexpr int P4_PENDING_VOICE_ENV_RING = 4;
    static constexpr int P4_PENDING_VOICE_PKT_RING = 16;

    struct PendingVoiceEnvelope {
        bool valid;
        char senderName[32];
        char ve3Text[64];
    };

    struct PendingVoicePacket {
        bool    valid;
        uint8_t data[184];  // MAX_PACKET_PAYLOAD
        uint8_t len;
    };

    bool drainPendingVoiceEnvelope(PendingVoiceEnvelope& out) {
        xSemaphoreTake(_mutex, portMAX_DELAY);
        bool ok = false;
        if (_pending_voice_env_count > 0) {
            out = _pending_voice_env[_pending_voice_env_tail];
            _pending_voice_env[_pending_voice_env_tail].valid = false;
            _pending_voice_env_tail = (_pending_voice_env_tail + 1) % P4_PENDING_VOICE_ENV_RING;
            _pending_voice_env_count--;
            ok = true;
        }
        xSemaphoreGive(_mutex);
        return ok;
    }

    bool drainPendingVoicePacket(PendingVoicePacket& out) {
        xSemaphoreTake(_mutex, portMAX_DELAY);
        bool ok = false;
        if (_pending_voice_pkt_count > 0) {
            out = _pending_voice_pkt[_pending_voice_pkt_tail];
            _pending_voice_pkt[_pending_voice_pkt_tail].valid = false;
            _pending_voice_pkt_tail = (_pending_voice_pkt_tail + 1) % P4_PENDING_VOICE_PKT_RING;
            _pending_voice_pkt_count--;
            ok = true;
        }
        xSemaphoreGive(_mutex);
        return ok;
    }

    // =====================================================================
    // Voice over LoRa by flood (meck_task). See MECK_VOICE_* at the top.
    // The handlers are set by meck_app.cpp, which owns the MeckVoice state;
    // all three are called from the mesh loop, on meck_task.
    // =====================================================================
    typedef void (*VoiceChannelHandler)(const uint8_t* data, uint8_t len);
    // Returns the reply length written to 'reply' (0 = no reply).
    typedef uint8_t (*VoiceRequestHandler)(const ContactInfo& from, const uint8_t* data,
                                           uint8_t len, uint8_t* reply);
    // Returns true if the response was a voice report (consumed).
    typedef bool (*VoiceResponseHandler)(const ContactInfo& from, const uint8_t* data, uint8_t len);
    void setVoiceChannelHandler(VoiceChannelHandler h)   { _voiceChanHandler = h; }
    void setVoiceRequestHandler(VoiceRequestHandler h)   { _voiceReqHandler = h; }
    void setVoiceResponseHandler(VoiceResponseHandler h) { _voiceRespHandler = h; }

    // Index of the MECK_VOICE_CHANNEL channel, or -1 if it hasn't been added.
    int findVoiceChannel() {
        ChannelDetails ch;
        for (uint8_t i = 0; i < MAX_GROUP_CHANNELS; i++) {
            if (getChannel(i, ch) && strcasecmp(ch.name, MECK_VOICE_CHANNEL) == 0) return i;
        }
        return -1;
    }

    // Channel data on the voice channel, flood-scoped to MECK_VOICE_REGION.
    bool voiceSendChannel(int channel_idx, const uint8_t* data, uint8_t len,
                          uint32_t delay_millis) {
        ChannelDetails ch;
        if (channel_idx < 0 || !getChannel(channel_idx, ch)) return false;
        if (len > MAX_GROUP_DATA_LENGTH) return false;
        // Same layout as BaseChatMesh::sendGroupData: data_type (LE), data_len, data.
        uint8_t temp[3 + MAX_GROUP_DATA_LENGTH];
        temp[0] = (uint8_t)(MECK_VOICE_DATA_TYPE & 0xFF);
        temp[1] = (uint8_t)(MECK_VOICE_DATA_TYPE >> 8);
        temp[2] = len;
        memcpy(&temp[3], data, len);
        mesh::Packet* pkt = createGroupDatagram(PAYLOAD_TYPE_GRP_DATA, ch.channel, temp, 3 + len);
        if (!pkt) return false;
        TransportKey scope;
        deriveScopeKey(MECK_VOICE_REGION, scope.key);
        sendFloodWithScope(scope, pkt, delay_millis);
        return true;
    }

    // Encrypted request to a contact: direct along its path if 'direct' and it
    // has one, otherwise flood-scoped to MECK_VOICE_REGION.
    bool voiceSendRequest(const ContactInfo& to, const uint8_t* data, uint8_t len,
                          uint32_t delay_millis, bool direct) {
        if (4 + (int)len > MAX_PACKET_PAYLOAD - CIPHER_MAC_SIZE - (CIPHER_BLOCK_SIZE - 1)) return false;
        // Same layout as BaseChatMesh::sendRequest: 4-byte tag, then the request.
        uint8_t temp[MAX_PACKET_PAYLOAD];
        uint32_t tag = getRTCClock()->getCurrentTimeUnique();
        memcpy(temp, &tag, 4);
        memcpy(&temp[4], data, len);
        mesh::Packet* pkt = createDatagram(PAYLOAD_TYPE_REQ, to.id, to.getSharedSecret(self_id),
                                           temp, 4 + len);
        if (!pkt) return false;
        if (direct && to.out_path_len != OUT_PATH_UNKNOWN) {
            sendDirect(pkt, to.out_path, to.out_path_len, delay_millis);
        } else {
            TransportKey scope;
            deriveScopeKey(MECK_VOICE_REGION, scope.key);
            sendFloodWithScope(scope, pkt, delay_millis);
        }
        return true;
    }

    // ---- Picture chunk pending ring ----
    static constexpr int P4_PENDING_PIC_RING = 8;

    struct PendingPicChunk {
        bool valid;
        uint8_t channel_idx;
        char text[200];   // raw [PD:...] message
        char sender[32];
    };

    bool drainPendingPicChunk(PendingPicChunk& out) {
        xSemaphoreTake(_mutex, portMAX_DELAY);
        bool ok = false;
        if (_pending_pic_count > 0) {
            out = _pending_pic_chunk[_pending_pic_tail];
            _pending_pic_chunk[_pending_pic_tail].valid = false;
            _pending_pic_tail = (_pending_pic_tail + 1) % P4_PENDING_PIC_RING;
            _pending_pic_count--;
            ok = true;
        }
        xSemaphoreGive(_mutex);
        return ok;
    }

    // =====================================================================
    // Repeater Admin — over-the-mesh login + status + CLI + telemetry
    // ---------------------------------------------------------------------
    // Four UI-callable methods, each a thin wrapper around the inherited
    // BaseChatMesh send primitives (sendLogin / sendCommandData /
    // sendRequest). They populate the matching pending-tag handle so the
    // overridden onContactResponse / onCommandDataRecv can route the
    // matching reply back into a pending-response ring, where the LVGL
    // task drains it on its periodic tick.
    //
    // None of these methods should be called from the LVGL task directly
    // — they touch the radio path. The UI-side caller (target.h /
    // meck_app.cpp, piece 2) queues each request and the meck_task
    // drains the queue between mesh.loop() iterations. Same SPI-race
    // avoidance as the DM and channel send paths.
    //
    // Single-session policy: only one admin session is active at a time.
    // Calling uiLoginToRepeater for a new contact while a session is
    // already live tears the prior session down (clears _admin_*
    // members and the pending tags). This matches the upstream UITask
    // behaviour and means the UI doesn't have to track multiple
    // simultaneous sessions.
    // =====================================================================

    // Initiate a login to a repeater/room-server. Forces flood routing
    // for the login itself (mirroring upstream MyMesh::uiLoginToRepeater)
    // because a stale direct path is a common cause of login failure on
    // a mobile or recently-rebooted repeater. The contact's existing
    // out_path is preserved across the call.
    //
    // For ADV_TYPE_ROOM contacts, resets sync_since so the room server
    // re-syncs all posts to us. Mirrors upstream behaviour.
    //
    // On success the caller's est_timeout_ms is populated with the
    // mesh-layer estimate for the round trip. Returns false on
    // contact-lookup failure or MSG_SEND_FAILED.
    bool uiLoginToRepeater(int contact_idx, const char* password,
                           uint32_t& est_timeout_ms) {
        if (!password) return false;
        if (contact_idx < 0) return false;

        ContactInfo contact;
        if (!getContactByIdx((uint32_t)contact_idx, contact)) {
            printf("Meck: uiLogin idx %d not found\n", contact_idx);
            return false;
        }

        ContactInfo* recipient = lookupContactByPubKey(contact.id.pub_key, PUB_KEY_SIZE);
        if (!recipient) {
            printf("Meck: uiLogin pub_key lookup failed for idx %d\n", contact_idx);
            return false;
        }

        // Save the existing out_path so we can restore it after the
        // login attempt regardless of outcome. The flood routing forced
        // here is only meant to cover the round-trip of this one
        // request; subsequent admin requests will use whatever path the
        // contact has at that point (which may itself be refreshed if
        // the repeater's login response included a new path).
        uint8_t save_out_path_len = recipient->out_path_len;
        recipient->out_path_len = OUT_PATH_UNKNOWN;

        // Room-server-specific: reset sync_since so the server pushes
        // every post we don't already have. Upstream MyMesh.cpp does
        // the same thing inside uiLoginToRepeater.
        if (recipient->type == ADV_TYPE_ROOM) {
            recipient->sync_since = 0;
        }

        est_timeout_ms = 0;
        int result = sendLogin(*recipient, password, est_timeout_ms);

        // Restore the original out_path so non-login traffic to this
        // contact (subsequent admin commands, DMs, etc.) keeps using
        // whatever path is current. The login machinery internally
        // updates recipient->out_path on a successful flood round-trip
        // anyway, so restoring our saved copy is correct here.
        recipient->out_path_len = save_out_path_len;

        if (result == MSG_SEND_FAILED) {
            printf("Meck: uiLogin to %s FAILED\n", recipient->name);
            est_timeout_ms = 0;
            return false;
        }

        // Tear down any previous session and start a new one. The
        // login response is matched by contact pub_key prefix (mirrors
        // upstream's _admin_contact_idx + pending_login matching),
        // not by tag — sendLogin doesn't return a tag.
        clearAdminSession();
        memcpy(&_pending_login_pk, recipient->id.pub_key, 4);
        _admin_contact_idx = contact_idx;

        printf("Meck: uiLogin to %s sent (flood), timeout=%ums, pending_pk=0x%08X\n",
               recipient->name, (unsigned)est_timeout_ms, (unsigned)_pending_login_pk);
        return true;
    }

    // Request the repeater's status block (REQ_TYPE_GET_STATUS). The
    // response is a 4-byte tag + 56-byte RepeaterStats. Tag is captured
    // in _pending_status_tag so onContactResponse can match the reply.
    //
    // Allowed for both guest and admin sessions — the repeater itself
    // permits status reads for guests. Caller is responsible for
    // gating UI availability if needed.
    bool uiSendStatusRequest(int contact_idx, uint32_t& est_timeout_ms) {
        if (contact_idx < 0) return false;

        ContactInfo contact;
        if (!getContactByIdx((uint32_t)contact_idx, contact)) {
            printf("Meck: uiStatus idx %d not found\n", contact_idx);
            return false;
        }

        ContactInfo* recipient = lookupContactByPubKey(contact.id.pub_key, PUB_KEY_SIZE);
        if (!recipient) {
            printf("Meck: uiStatus pub_key lookup failed for idx %d\n", contact_idx);
            return false;
        }

        uint32_t tag = 0;
        est_timeout_ms = 0;
        int result = sendRequest(*recipient, REQ_TYPE_GET_STATUS, tag, est_timeout_ms);
        if (result == MSG_SEND_FAILED) {
            printf("Meck: uiStatus to %s FAILED\n", recipient->name);
            est_timeout_ms = 0;
            return false;
        }

        _pending_status_tag = tag;
        printf("Meck: uiStatus to %s (%s) tag=0x%08X timeout=%ums\n",
               recipient->name,
               result == MSG_SEND_SENT_FLOOD ? "flood" : "direct",
               (unsigned)tag, (unsigned)est_timeout_ms);
        return true;
    }

    // Send a CLI text command to the repeater (e.g. "neighbors", "get
    // radio", "set tx 20"). CLI responses come back via
    // onCommandDataRecv as text — they don't share the tag-matching
    // mechanism used by binary requests. The UI matches the response
    // simply by checking _admin_contact_idx against the sender at
    // dispatch time.
    bool uiSendCliCommand(int contact_idx, const char* command,
                          uint32_t& est_timeout_ms) {
        if (!command) return false;
        if (contact_idx < 0) return false;

        ContactInfo contact;
        if (!getContactByIdx((uint32_t)contact_idx, contact)) {
            printf("Meck: uiCli idx %d not found\n", contact_idx);
            return false;
        }

        ContactInfo* recipient = lookupContactByPubKey(contact.id.pub_key, PUB_KEY_SIZE);
        if (!recipient) {
            printf("Meck: uiCli pub_key lookup failed for idx %d\n", contact_idx);
            return false;
        }

        uint32_t timestamp = getRTCClock()->getCurrentTimeUnique();
        est_timeout_ms = 0;
        int result = sendCommandData(*recipient, timestamp, 0, TXT_TYPE_CLI_DATA, command, est_timeout_ms);
        if (result == MSG_SEND_FAILED) {
            printf("Meck: uiCli to %s FAILED: %s\n", recipient->name, command);
            est_timeout_ms = 0;
            return false;
        }

        // CLI command tracking — we don't have a tag to match the
        // response against, so we just associate the most recent
        // outgoing CLI command's send time. Multiple in-flight CLI
        // commands aren't supported (and the UI is single-screen so
        // there shouldn't be any anyway).
        _last_cli_sent_ms = millis();
        _last_cli_timeout_ms = est_timeout_ms;
        _cli_response_pending = true;

        _admin_contact_idx = contact_idx;
        printf("Meck: uiCli to %s (%s) timeout=%ums: %s\n",
               recipient->name,
               result == MSG_SEND_SENT_FLOOD ? "flood" : "direct",
               (unsigned)est_timeout_ms, command);
        return true;
    }

    // ------------------------------------------------------------------
    // Companion-side repeater admin wrappers
    // ------------------------------------------------------------------
    //
    // Called by MeckCompanion::handleCmdFrame for CMD_SEND_LOGIN,
    // CMD_SEND_STATUS_REQ, CMD_HAS_CONNECTION, and CMD_LOGOUT. These
    // mirror the on-device ui* methods but use companion-specific
    // pending state (_companion_pending_*) so the app and device admin
    // sessions can't capture each other's responses. They deliberately
    // leave _admin_contact_idx, _pending_login_pk, _pending_status_tag,
    // and _cli_response_pending untouched.

    // Initiate a login to a repeater from the companion app. Forces
    // flood routing for the login itself (out_path is temporarily
    // blanked and restored after) per the same reasoning as
    // uiLoginToRepeater. Resets sync_since for ADV_TYPE_ROOM contacts.
    // Returns false on contact lookup failure or MSG_SEND_FAILED.
    bool companionLoginToRepeater(const uint8_t* pub_key, const char* password,
                                  uint32_t& est_timeout_ms, uint8_t& is_flood) {
        if (!pub_key || !password) return false;
        ContactInfo* recipient = lookupContactByPubKey(pub_key, PUB_KEY_SIZE);
        if (!recipient) {
            printf("Meck: companionLogin pub_key lookup failed\n");
            return false;
        }

        uint8_t save_out_path_len = recipient->out_path_len;
        recipient->out_path_len = OUT_PATH_UNKNOWN;

        if (recipient->type == ADV_TYPE_ROOM) {
            recipient->sync_since = 0;
        }

        est_timeout_ms = 0;
        int result = sendLogin(*recipient, password, est_timeout_ms);
        recipient->out_path_len = save_out_path_len;

        if (result == MSG_SEND_FAILED) {
            printf("Meck: companionLogin to %s FAILED\n", recipient->name);
            est_timeout_ms = 0;
            return false;
        }

        is_flood = (result == MSG_SEND_SENT_FLOOD) ? 1 : 0;
        memcpy(&_companion_pending_login_pk, recipient->id.pub_key, 4);

        printf("Meck: companionLogin to %s sent (%s), timeout=%ums, pending_pk=0x%08X\n",
               recipient->name, is_flood ? "flood" : "direct",
               (unsigned)est_timeout_ms, (unsigned)_companion_pending_login_pk);
        return true;
    }

    // Request the repeater's status block on behalf of the companion.
    // Returns the sendRequest tag in `tag` so the app can match it
    // against the eventual PUSH_CODE_STATUS_RESPONSE frame.
    bool companionSendStatusRequest(const uint8_t* pub_key, uint32_t& tag,
                                    uint32_t& est_timeout_ms, uint8_t& is_flood) {
        if (!pub_key) return false;
        ContactInfo* recipient = lookupContactByPubKey(pub_key, PUB_KEY_SIZE);
        if (!recipient) {
            printf("Meck: companionStatus pub_key lookup failed\n");
            return false;
        }

        tag = 0;
        est_timeout_ms = 0;
        int result = sendRequest(*recipient, REQ_TYPE_GET_STATUS, tag, est_timeout_ms);
        if (result == MSG_SEND_FAILED) {
            printf("Meck: companionStatus to %s FAILED\n", recipient->name);
            est_timeout_ms = 0;
            return false;
        }

        is_flood = (result == MSG_SEND_SENT_FLOOD) ? 1 : 0;
        _companion_pending_status_tag = tag;

        printf("Meck: companionStatus to %s (%s) tag=0x%08X timeout=%ums\n",
               recipient->name, is_flood ? "flood" : "direct",
               (unsigned)tag, (unsigned)est_timeout_ms);
        return true;
    }

    // Query whether a keep-alive session is currently active for a
    // given contact pub_key. Pure pass-through to BaseChatMesh.
    bool companionHasConnection(const uint8_t* pub_key) {
        if (!pub_key) return false;
        return hasConnectionTo(pub_key);
    }

    // End the keep-alive session for a contact. Pure pass-through to
    // BaseChatMesh.
    void companionLogout(const uint8_t* pub_key) {
        if (!pub_key) return;
        stopConnection(pub_key);
        printf("Meck: companionLogout\n");
    }

    // Send a raw binary request to a repeater on behalf of the companion
    // app. The req_data buffer is whatever the app packed (e.g.
    // REQ_TYPE_GET_NEIGHBOURS + prefix_len + offset + count). The
    // returned tag is stored in _companion_pending_binary_tag so the
    // response can be matched in onContactResponse and pushed to the
    // app via PUSH_CODE_BINARY_RESPONSE.
    bool companionSendBinaryReq(const uint8_t* pub_key,
                                const uint8_t* req_data, int req_data_len,
                                uint32_t& tag, uint32_t& est_timeout_ms,
                                uint8_t& is_flood) {
        if (!pub_key || !req_data || req_data_len <= 0) return false;
        ContactInfo* recipient = lookupContactByPubKey(pub_key, PUB_KEY_SIZE);
        if (!recipient) {
            printf("Meck: companionBinaryReq pub_key lookup failed\n");
            return false;
        }

        tag = 0;
        est_timeout_ms = 0;
        int result = sendRequest(*recipient, (uint8_t*)req_data, req_data_len,
                                 tag, est_timeout_ms);
        if (result == MSG_SEND_FAILED) {
            printf("Meck: companionBinaryReq to %s FAILED\n", recipient->name);
            est_timeout_ms = 0;
            return false;
        }

        is_flood = (result == MSG_SEND_SENT_FLOOD) ? 1 : 0;
        _companion_pending_binary_tag = tag;

        printf("Meck: companionBinaryReq to %s (%s) tag=0x%08X timeout=%ums "
               "req_type=0x%02X req_len=%d\n",
               recipient->name, is_flood ? "flood" : "direct",
               (unsigned)tag, (unsigned)est_timeout_ms,
               (unsigned)req_data[0], req_data_len);
        return true;
    }

    // Anonymous request on behalf of the app (CMD_SEND_ANON_REQ, 57;
    // FIRMWARE_VER_CODE 13+), e.g. asking a repeater found by the app's
    // Discover nodes for its name. As upstream and Meck Watch: a node that
    // isn't a contact gets a temporary slot (addAnonContact: never saved,
    // not in the contact list) so its reply can be matched and decrypted,
    // and the request goes zero-hop direct. The reply is matched by tag in
    // onContactResponse through _companion_pending_binary_tag (upstream
    // uses one pending_req for commands 50 and 57) and pushed to the app as
    // PUSH_CODE_BINARY_RESPONSE. Returns the sendAnonReq result
    // (MSG_SEND_FAILED when there is no slot or the send failed).
    int companionSendAnonReq(const uint8_t* pub_key, const uint8_t* data, int data_len,
                             uint32_t& tag, uint32_t& est_timeout_ms) {
        ContactInfo* recipient = lookupContactByPubKey(pub_key, PUB_KEY_SIZE);
        ContactInfo anon;
        if (recipient == NULL) {  // FIRMWARE_VER_CODE 13+, allow non-contact requests
            memset(&anon, 0, sizeof(anon));
            memcpy(anon.id.pub_key, pub_key, PUB_KEY_SIZE);
            anon.out_path_len = 0;      // default to zero-hop direct
            anon.type = ADV_TYPE_NONE;  // unknown
            anon.lastmod = getRTCClock()->getCurrentTime();

            if (addAnonContact(anon)) recipient = &anon;
        }
        if (!recipient) {
            printf("Meck: companionAnonReq no temporary slot\n");
            return MSG_SEND_FAILED;
        }

        tag = 0;
        est_timeout_ms = 0;
        int result = sendAnonReq(*recipient, data, (uint8_t)data_len, tag, est_timeout_ms);
        if (result == MSG_SEND_FAILED) {
            printf("Meck: companionAnonReq FAILED\n");
            est_timeout_ms = 0;
            return result;
        }
        _companion_pending_binary_tag = tag;
        printf("Meck: companionAnonReq to [%02X%02X] (%s) tag=0x%08X timeout=%ums len=%d\n",
               pub_key[0], pub_key[1],
               result == MSG_SEND_SENT_FLOOD ? "flood" : "direct",
               (unsigned)tag, (unsigned)est_timeout_ms, data_len);
        return result;
    }

    // Control data from the app (CMD_SEND_CONTROL_DATA, 55), e.g. the app's
    // Discover nodes request. Sent zero-hop, as upstream. Replies reach the
    // app through onControlDataRecv (PUSH_CODE_CONTROL_DATA).
    bool companionSendControlData(const uint8_t* data, int len) {
        mesh::Packet* pkt = createControlData(data, (size_t)len);
        if (!pkt) return false;
        sendZeroHop(pkt);
        return true;
    }

    // Trace from the app (CMD_SEND_TRACE_PATH, 36), as Meck: the app supplies
    // the tag, auth code, flags (low 2 bits = hash size as a shift) and the
    // hop hashes. The result reaches the app through onTraceRecv
    // (PUSH_CODE_TRACE_DATA). Returns false when no packet is free.
    bool companionSendTrace(uint32_t tag, uint32_t auth, uint8_t flags,
                            const uint8_t* path, uint8_t path_len,
                            uint32_t& est_timeout_ms) {
        mesh::Packet* pkt = createTrace(tag, auth, flags);
        if (!pkt) return false;
        sendDirect(pkt, path, path_len);
        uint32_t t = _radio->getEstAirtimeFor(pkt->payload_len + pkt->path_len + 2);
        est_timeout_ms = calcDirectTimeoutMillisFor(t, path_len >> (flags & 0x03));
        printf("Meck: companionSendTrace tag=0x%08X flags=%u path_len=%u\n",
               (unsigned)tag, (unsigned)flags, (unsigned)path_len);
        return true;
    }

    // Path discovery from the app (CMD_SEND_PATH_DISCOVERY_REQ, 52), as Meck:
    // a flooded base-telemetry request. The reply's path out and back is
    // pushed to the app from onContactPathRecv
    // (PUSH_CODE_PATH_DISCOVERY_RESPONSE). Returns the sendRequest result.
    int companionSendPathDiscovery(ContactInfo& recipient, uint32_t& tag,
                                   uint32_t& est_timeout_ms) {
        uint8_t req_data[9];
        req_data[0] = REQ_TYPE_GET_TELEMETRY_DATA;
        req_data[1] = (uint8_t)~0x01;   // inverse permissions mask: base telemetry only (TELEM_PERM_BASE)
        memset(&req_data[2], 0, 3);     // reserved
        getRNG()->random(&req_data[5], 4);   // random blob to help make packet-hash unique
        uint8_t save = recipient.out_path_len;   // temporarily force sendRequest() to flood
        recipient.out_path_len = OUT_PATH_UNKNOWN;
        int result = sendRequest(recipient, req_data, sizeof(req_data), tag, est_timeout_ms);
        recipient.out_path_len = save;
        if (result != MSG_SEND_FAILED) _companion_pending_discovery_tag = tag;
        return result;
    }

    // Telemetry request from the app (CMD_SEND_TELEMETRY_REQ, 39). The reply
    // is matched by tag in onContactResponse and pushed as
    // PUSH_CODE_TELEMETRY_RESPONSE. Returns the sendRequest result.
    int companionSendTelemetryReq(const ContactInfo& recipient, uint32_t& tag,
                                  uint32_t& est_timeout_ms) {
        int result = sendRequest(recipient, REQ_TYPE_GET_TELEMETRY_DATA, tag, est_timeout_ms);
        if (result != MSG_SEND_FAILED) _companion_pending_telemetry_tag = tag;
        return result;
    }

#if MECK_BLE_GARMIN
    // Garmin watch "Heard by" (CMD 0x72): n = 0 is the most recent channel
    // send, n = 1 the one before. NULL when there is no such slot or it has
    // expired.
    const P4SentTrack* getSentTrack(uint8_t n) const {
        if (n >= P4_SENT_TRACK_SIZE) return NULL;
        const P4SentTrack* t = &_sent_track[(_sent_track_idx - 1 - n + 2 * P4_SENT_TRACK_SIZE) % P4_SENT_TRACK_SIZE];
        if (!t->active || (millis() - t->sent_millis) > P4_SENT_TRACK_EXPIRY_MS) return NULL;
        return t;
    }
#endif

    // Request the repeater's telemetry data (REQ_TYPE_GET_TELEMETRY_DATA).
    // Response payload is a CayenneLPP buffer — variable-length, parsed
    // by the UI side. Common fields: voltage (type 0x74), temperature
    // (type 0x67). Some repeater builds include additional sensor
    // values; most don't.
    bool uiSendTelemetryRequest(int contact_idx, uint32_t& est_timeout_ms) {
        if (contact_idx < 0) return false;

        ContactInfo contact;
        if (!getContactByIdx((uint32_t)contact_idx, contact)) {
            printf("Meck: uiTelem idx %d not found\n", contact_idx);
            return false;
        }

        ContactInfo* recipient = lookupContactByPubKey(contact.id.pub_key, PUB_KEY_SIZE);
        if (!recipient) {
            printf("Meck: uiTelem pub_key lookup failed for idx %d\n", contact_idx);
            return false;
        }

        uint32_t tag = 0;
        est_timeout_ms = 0;
        int result = sendRequest(*recipient, REQ_TYPE_GET_TELEMETRY_DATA, tag, est_timeout_ms);
        if (result == MSG_SEND_FAILED) {
            printf("Meck: uiTelem to %s FAILED\n", recipient->name);
            est_timeout_ms = 0;
            return false;
        }

        _pending_telemetry_tag = tag;
        printf("Meck: uiTelem to %s (%s) tag=0x%08X timeout=%ums\n",
               recipient->name,
               result == MSG_SEND_SENT_FLOOD ? "flood" : "direct",
               (unsigned)tag, (unsigned)est_timeout_ms);
        return true;
    }

    // Request a page of the repeater's neighbour list
    // (REQ_TYPE_GET_NEIGHBOURS). Unlike the text-mode `neighbors` CLI
    // command (which is hard-capped at ~8 entries by the repeater's
    // reply buffer), this binary form supports pagination: the caller
    // requests count entries starting from offset, the repeater
    // responds with the total it has plus up to count entries from
    // the requested offset, and the UI iterates until it has the lot.
    //
    // Request payload layout (matches upstream MyMesh.cpp's parser):
    //   [0]    req_type      = REQ_TYPE_GET_NEIGHBOURS
    //   [1]    request_version (0)
    //   [2]    count          (max entries to return in this page)
    //   [3-4]  offset         (little-endian)
    //   [5]    order_by       (0=newest..oldest, 1=oldest..newest,
    //                          2=strongest..weakest, 3=weakest..strongest)
    //   [6]    pubkey_prefix_length (bytes of pubkey to include per entry)
    //   [7-10] random uniqueness blob (zeros are fine; sendRequest's
    //          tag at bytes 0-3 already provides packet-hash uniqueness)
    bool uiSendNeighboursRequest(int contact_idx,
                                  uint8_t count,
                                  uint16_t offset,
                                  uint8_t order_by,
                                  uint8_t pubkey_prefix_length,
                                  uint32_t& est_timeout_ms) {
        if (contact_idx < 0) return false;

        ContactInfo contact;
        if (!getContactByIdx((uint32_t)contact_idx, contact)) {
            printf("Meck: uiNeighbours idx %d not found\n", contact_idx);
            return false;
        }

        ContactInfo* recipient = lookupContactByPubKey(contact.id.pub_key, PUB_KEY_SIZE);
        if (!recipient) {
            printf("Meck: uiNeighbours pub_key lookup failed for idx %d\n", contact_idx);
            return false;
        }

        uint8_t req[11] = {};
        req[0] = REQ_TYPE_GET_NEIGHBOURS;
        req[1] = 0;  // request_version
        req[2] = count;
        memcpy(&req[3], &offset, 2);
        req[5] = order_by;
        req[6] = pubkey_prefix_length;
        // req[7..10] left as zeros; sendRequest's tag prefix supplies
        // packet uniqueness on its own.

        uint32_t tag = 0;
        est_timeout_ms = 0;
        int result = sendRequest(*recipient, req, sizeof(req), tag, est_timeout_ms);
        if (result == MSG_SEND_FAILED) {
            printf("Meck: uiNeighbours to %s FAILED\n", recipient->name);
            est_timeout_ms = 0;
            return false;
        }

        _pending_neighbours_tag = tag;
        _pending_neighbours_offset = offset;
        _pending_neighbours_prefix_len = pubkey_prefix_length;
        printf("Meck: uiNeighbours to %s (%s) tag=0x%08X count=%u offset=%u "
               "order=%u prefix_len=%u timeout=%ums\n",
               recipient->name,
               result == MSG_SEND_SENT_FLOOD ? "flood" : "direct",
               (unsigned)tag, (unsigned)count, (unsigned)offset,
               (unsigned)order_by, (unsigned)pubkey_prefix_length,
               (unsigned)est_timeout_ms);
        return true;
    }

    // Tear down the active admin session. Called when switching to a
    // different repeater's login, when the user backs out of the admin
    // screen, or before initiating a fresh login. Clears the
    // _admin_contact_idx and all pending tags so stale responses (e.g.
    // a status reply that arrives after the user left the screen)
    // don't fire UI callbacks against a session that's no longer
    // active.
    void clearAdminSession() {
        _admin_contact_idx = -1;
        _admin_is_admin = false;
        _admin_permissions = 0;
        _admin_fw_ver_level = 0;
        _admin_clock_at_login = 0;
        _pending_login_pk = 0;
        _pending_status_tag = 0;
        _pending_telemetry_tag = 0;
        _pending_neighbours_tag = 0;
        _pending_neighbours_offset = 0;
        _pending_neighbours_prefix_len = 0;
        _cli_response_pending = false;
        _last_cli_sent_ms = 0;
        _last_cli_timeout_ms = 0;
    }

    int getAdminContactIdx() const { return _admin_contact_idx; }
    bool isAdminSessionActive() const { return _admin_contact_idx >= 0; }

    // =====================================================================
    // Pending admin response rings — drained by the LVGL task
    // ---------------------------------------------------------------------
    // Same shape as PendingDMRecv. onContactResponse / onCommandDataRecv
    // (mesh task context) fill these; the LVGL task drains them on its
    // periodic tick via the four drain methods below.
    //
    // Each ring is small (size 2) because admin responses are
    // single-shot and the LVGL task drains within a frame or two. The
    // ring exists mainly to absorb a response that lands between two
    // LVGL ticks, not to buffer bursts.
    // =====================================================================
    static constexpr int P4_PENDING_ADMIN_RING = 2;

    struct PendingAdminLogin {
        bool     valid;
        bool     success;
        uint8_t  is_admin;          // login response byte 6 (1 = admin, 0 = guest)
        uint8_t  permissions;       // login response byte 7
        uint8_t  fw_ver_level;      // login response byte 12
        uint32_t clock_tag;         // bytes 0..3 of login response — "Clock · At Login"
        int      contact_idx;       // contact this login was for
    };

    struct PendingAdminStatus {
        bool          valid;
        RepeaterStats stats;
        uint32_t      clock_tag;    // bytes 0..3 of response — used as a refreshed clock readout
        int           contact_idx;
    };

    struct PendingAdminCli {
        bool valid;
        char text[256];             // CLI replies are usually short; truncate at 256 with NUL
        int  contact_idx;
    };

    struct PendingAdminTelemetry {
        bool     valid;
        uint8_t  lpp[160];          // CayenneLPP buffer; cap at 160 (telemetry is small)
        uint8_t  lpp_len;
        uint32_t clock_tag;
        int      contact_idx;
    };

    // ---- Neighbours response (REQ_TYPE_GET_NEIGHBOURS) ----
    // Each request returns one page of up to MECK_NEIGHBOURS_MAX_PAGE
    // entries plus the total count of neighbours on the repeater. The
    // UI iterates with incrementing offset until it has received
    // total_count entries. Per-entry layout matches the wire format
    // (4-byte pubkey prefix + 4-byte heard_seconds_ago + 1-byte snr*4),
    // sized for prefix_length=4 which is what the UI requests.
    static constexpr int MECK_NEIGHBOURS_MAX_PAGE = 14;
    struct NeighbourEntry {
        uint8_t  prefix[4];          // first 4 bytes of pubkey
        uint32_t secs_ago;           // heard_seconds_ago from RTC at reply time
        int8_t   snr_x4;             // SNR * 4 (divide by 4.0 for dB)
    };
    struct PendingAdminNeighbours {
        bool          valid;
        uint16_t      total_count;   // total neighbours on the repeater
        uint16_t      page_count;    // entries in this page (≤ MECK_NEIGHBOURS_MAX_PAGE)
        uint16_t      offset;        // offset this page was requested with
        NeighbourEntry entries[MECK_NEIGHBOURS_MAX_PAGE];
        int           contact_idx;
    };

    bool drainPendingAdminLogin(PendingAdminLogin& out) {
        xSemaphoreTake(_mutex, portMAX_DELAY);
        bool ok = false;
        if (_pending_admin_login_count > 0) {
            out = _pending_admin_login[_pending_admin_login_tail];
            _pending_admin_login[_pending_admin_login_tail].valid = false;
            _pending_admin_login_tail = (_pending_admin_login_tail + 1) % P4_PENDING_ADMIN_RING;
            _pending_admin_login_count--;
            ok = true;
        }
        xSemaphoreGive(_mutex);
        return ok;
    }

    bool drainPendingAdminStatus(PendingAdminStatus& out) {
        xSemaphoreTake(_mutex, portMAX_DELAY);
        bool ok = false;
        if (_pending_admin_status_count > 0) {
            out = _pending_admin_status[_pending_admin_status_tail];
            _pending_admin_status[_pending_admin_status_tail].valid = false;
            _pending_admin_status_tail = (_pending_admin_status_tail + 1) % P4_PENDING_ADMIN_RING;
            _pending_admin_status_count--;
            ok = true;
        }
        xSemaphoreGive(_mutex);
        return ok;
    }

    bool drainPendingAdminCli(PendingAdminCli& out) {
        xSemaphoreTake(_mutex, portMAX_DELAY);
        bool ok = false;
        if (_pending_admin_cli_count > 0) {
            out = _pending_admin_cli[_pending_admin_cli_tail];
            _pending_admin_cli[_pending_admin_cli_tail].valid = false;
            _pending_admin_cli_tail = (_pending_admin_cli_tail + 1) % P4_PENDING_ADMIN_RING;
            _pending_admin_cli_count--;
            ok = true;
        }
        xSemaphoreGive(_mutex);
        return ok;
    }

    bool drainPendingAdminTelemetry(PendingAdminTelemetry& out) {
        xSemaphoreTake(_mutex, portMAX_DELAY);
        bool ok = false;
        if (_pending_admin_telemetry_count > 0) {
            out = _pending_admin_telemetry[_pending_admin_telemetry_tail];
            _pending_admin_telemetry[_pending_admin_telemetry_tail].valid = false;
            _pending_admin_telemetry_tail = (_pending_admin_telemetry_tail + 1) % P4_PENDING_ADMIN_RING;
            _pending_admin_telemetry_count--;
            ok = true;
        }
        xSemaphoreGive(_mutex);
        return ok;
    }

    bool drainPendingAdminNeighbours(PendingAdminNeighbours& out) {
        xSemaphoreTake(_mutex, portMAX_DELAY);
        bool ok = false;
        if (_pending_admin_neighbours_count > 0) {
            out = _pending_admin_neighbours[_pending_admin_neighbours_tail];
            _pending_admin_neighbours[_pending_admin_neighbours_tail].valid = false;
            _pending_admin_neighbours_tail = (_pending_admin_neighbours_tail + 1) % P4_PENDING_ADMIN_RING;
            _pending_admin_neighbours_count--;
            ok = true;
        }
        xSemaphoreGive(_mutex);
        return ok;
    }

    // =====================================================================
    // Channel management — add, delete, save, load
    // =====================================================================

    // Create a channel. '#' prefix = public (SHA-256 derived secret from
    // the name, matches all MeshCore nodes). No '#' prefix = private
    // (random 16-byte secret via esp_random).
    void createChannel(const char* name) {
        ChannelDetails newCh;
        memset(&newCh, 0, sizeof(newCh));

        if (name[0] == '#') {
            // Public hashtag channel -- derive secret from SHA-256 of name
            strncpy(newCh.name, name, sizeof(newCh.name) - 1);
            newCh.name[sizeof(newCh.name) - 1] = '\0';

            uint8_t hash[32];
            mesh::Utils::sha256(hash, 32, (const uint8_t*)name, strlen(name));
            memcpy(newCh.channel.secret, hash, 16);
            printf("Meck: creating public channel '%s'\n", name);
        } else {
            // Private channel -- random 16-byte secret
            strncpy(newCh.name, name, sizeof(newCh.name) - 1);
            newCh.name[sizeof(newCh.name) - 1] = '\0';

            uint8_t secret[16];
            uint32_t r = 0;
            for (int i = 0; i < 16; i++) {
                if (i % 4 == 0) r = esp_random();
                secret[i] = (r >> ((i % 4) * 8)) & 0xFF;
            }
            memcpy(newCh.channel.secret, secret, 16);
            printf("Meck: creating private channel '%s'\n", name);
        }

        // Find next empty slot
        for (uint8_t i = 0; i < MAX_GROUP_CHANNELS; i++) {
            ChannelDetails existing;
            if (!getChannel(i, existing) || existing.name[0] == '\0') {
                if (setChannel(i, newCh)) {
                    saveChannels();
                    printf("Meck: channel '%s' created at idx %d\n", newCh.name, i);
                }
                return;
            }
        }
        printf("Meck: no empty slot for channel '%s'\n", name);
    }

    // Create a channel from a shared invite (name + pre-set secret).
    // Used when accepting a pending channel invite.
    void createChannelFromInvite(const char* name, const uint8_t* secret) {
        ChannelDetails newCh;
        memset(&newCh, 0, sizeof(newCh));
        strncpy(newCh.name, name, sizeof(newCh.name) - 1);
        newCh.name[sizeof(newCh.name) - 1] = '\0';
        memcpy(newCh.channel.secret, secret, 16);

        for (uint8_t i = 0; i < MAX_GROUP_CHANNELS; i++) {
            ChannelDetails existing;
            if (!getChannel(i, existing) || existing.name[0] == '\0') {
                if (setChannel(i, newCh)) {
                    saveChannels();
                    printf("Meck: accepted channel '%s' at idx %d\n", name, i);
                }
                return;
            }
        }
        printf("Meck: no empty slot for invited channel '%s'\n", name);
    }

    // --- Pending channel invites (received via DM) ---
    int getPendingInviteCount() const {
        int count = 0;
        for (int i = 0; i < MAX_PENDING_INVITES; i++) {
            if (_pendingInvites[i].active) count++;
        }
        return count;
    }
    const PendingChannelInvite* getPendingInvite(int idx) const {
        int seen = 0;
        for (int i = 0; i < MAX_PENDING_INVITES; i++) {
            if (_pendingInvites[i].active) {
                if (seen == idx) return &_pendingInvites[i];
                seen++;
            }
        }
        return nullptr;
    }
    bool addPendingInvite(const char* name, const uint8_t* secret, const char* senderName) {
        for (int i = 0; i < MAX_PENDING_INVITES; i++) {
            if (!_pendingInvites[i].active) {
                strncpy(_pendingInvites[i].name, name, 31);
                _pendingInvites[i].name[31] = '\0';
                memcpy(_pendingInvites[i].secret, secret, 16);
                strncpy(_pendingInvites[i].senderName, senderName, 31);
                _pendingInvites[i].senderName[31] = '\0';
                _pendingInvites[i].active = true;
                return true;
            }
        }
        return false; // no free slots
    }
    void removePendingInvite(int idx) {
        int seen = 0;
        for (int i = 0; i < MAX_PENDING_INVITES; i++) {
            if (_pendingInvites[i].active) {
                if (seen == idx) { _pendingInvites[i].active = false; return; }
                seen++;
            }
        }
    }

    // Build the [MECK:CH] share message for a channel and send it as a DM.
    // Returns true if the DM was queued successfully.
    bool shareChannelViaDM(int channel_idx, int contact_idx,
                           uint32_t* out_expected_ack = nullptr) {
        ChannelDetails ch;
        if (!getChannel(channel_idx, ch) || ch.name[0] == '\0') return false;

        ContactInfo contact;
        if (!getContactByIdx((uint32_t)contact_idx, contact)) return false;

        // Build share message: [MECK:CH]name|secret_hex
        char shareMsg[128];
        char hexSecret[33];
        mesh::Utils::toHex(hexSecret, ch.channel.secret, 16);
        snprintf(shareMsg, sizeof(shareMsg), "%s%s|%s",
                 MECK_CH_PREFIX, ch.name, hexSecret);

        return sendDirectMessage(contact_idx, shareMsg, out_expected_ack);
    }

    // Delete a channel by index, compact remaining channels down.
    // Stable identity for a channel, derived from its secret (SHA-256,
    // first 4 bytes). Message history files are keyed by this rather than
    // by slot index, so history follows the channel through any table
    // reshuffle. 0 is reserved as "no channel"; the astronomically
    // unlikely all-zero hash maps to 1.
    static uint32_t channelIdent(const uint8_t* secret) {
        uint8_t hash[32];
        mbedtls_sha256(secret, 32, hash, 0);
        uint32_t v = ((uint32_t)hash[0] << 24) | ((uint32_t)hash[1] << 16) |
                     ((uint32_t)hash[2] << 8)  |  (uint32_t)hash[3];
        return v ? v : 1;
    }

    // Identity of the channel currently occupying a slot; 0 if empty.
    uint32_t channelIdentAt(uint8_t idx) {
        ChannelDetails ch;
        if (!getChannel(idx, ch) || ch.name[0] == '\0') return 0;
        return channelIdent(ch.channel.secret);
    }

    void deleteChannel(uint8_t idx) {
        // Find total channel count
        int total = 0;
        for (uint8_t i = 0; i < MAX_GROUP_CHANNELS; i++) {
            ChannelDetails ch;
            if (getChannel(i, ch) && ch.name[0] != '\0') {
                total = i + 1;
            } else {
                break;
            }
        }

        // Drop the deleted channel's history file. Files are keyed by
        // channel identity, not slot, so the surviving channels' files
        // need no rename cascade -- they follow their channels wherever
        // the compact puts them.
        uint32_t dead_ident = channelIdentAt(idx);
        if (_store && dead_ident) {
            _store->deleteChannelMessageFile(dead_ident);
        }

        // Compact the in-RAM message rings the same way: shift each
        // surviving ring down one slot, then clear the now-vacated tail
        // slot. getMessages reads from the ring exclusively, so without
        // this step the new channel that ends up at slot N would inherit
        // the deleted channel's messages from RAM even though its file
        // on SD is now correct.
        xSemaphoreTake(_mutex, portMAX_DELAY);
        for (int i = idx; i < total - 1; i++) {
            if (_msgs_ch[i] && _msgs_ch[i + 1]) {
                memcpy(_msgs_ch[i], _msgs_ch[i + 1],
                       P4_MSG_PER_CHANNEL * sizeof(P4ChannelMessage));
            }
            _msg_count_ch[i]  = _msg_count_ch[i + 1];
            _msg_newest_ch[i] = _msg_newest_ch[i + 1];
            _msg_unread_ch[i] = _msg_unread_ch[i + 1];
        }
        if (total - 1 >= 0 && _msgs_ch[total - 1]) {
            memset(_msgs_ch[total - 1], 0,
                   P4_MSG_PER_CHANNEL * sizeof(P4ChannelMessage));
        }
        if (total - 1 >= 0) {
            _msg_count_ch[total - 1]  = 0;
            _msg_newest_ch[total - 1] = -1;
            _msg_unread_ch[total - 1] = 0;
        }
        xSemaphoreGive(_mutex);

        // Shift channels down to fill the gap
        for (int i = idx; i < total - 1; i++) {
            ChannelDetails next;
            if (getChannel(i + 1, next)) {
                setChannel(i, next);
            }
        }

        // Clear the last slot
        ChannelDetails empty;
        memset(&empty, 0, sizeof(empty));
        setChannel(total - 1, empty);
        saveChannels();

        // Shift the per-channel notification prefs the same way, so each
        // surviving channel keeps its own setting after the compact.
        // channel_notif[MAX_GROUP_CHANNELS] is the DM slot; the loop stays
        // below it. 0 = All (the default) for the vacated tail slot.
        if (_prefs) {
            for (int i = idx; i < total - 1; i++) {
                _prefs->channel_notif[i] = _prefs->channel_notif[i + 1];
            }
            if (total >= 1) _prefs->channel_notif[total - 1] = 0;
            savePrefs();
        }
        printf("Meck: deleted channel idx %d, compacted %d channels\n", idx, total);
    }

    // Count active channels
    int getActiveChannelCount() {
        int count = 0;
        for (int i = 0; i < MAX_GROUP_CHANNELS; i++) {
            ChannelDetails ch;
            if (getChannel(i, ch) && ch.name[0] != '\0') {
                count++;
            } else {
                break;  // channels are contiguous
            }
        }
        return count;
    }

    // Save all channels to P4DataStore (NVS + SD backup)
    void saveChannels() {
        if (!_store) return;

        P4ChannelRecord* records = (P4ChannelRecord*)calloc(MAX_GROUP_CHANNELS, sizeof(P4ChannelRecord));
        if (!records) {
            printf("Meck: saveChannels: alloc failed\n");
            return;
        }

        for (int i = 0; i < MAX_GROUP_CHANNELS; i++) {
            ChannelDetails ch;
            if (getChannel(i, ch) && ch.name[0] != '\0') {
                strncpy(records[i].name, ch.name, P4_CHANNEL_NAME_MAX - 1);
                memcpy(records[i].secret, ch.channel.secret, P4_CHANNEL_SECRET_LEN);
                records[i].active = 1;
                strncpy(records[i].scope_name, ch.scope_name, sizeof(records[i].scope_name) - 1);
                records[i].scope_name[sizeof(records[i].scope_name) - 1] = '\0';
            }
        }
        _store->saveChannels(records, MAX_GROUP_CHANNELS);
        free(records);
    }

    // Load channels from P4DataStore. Returns true if channels were loaded.
    bool loadChannels() {
        if (!_store) return false;

        P4ChannelRecord* records = (P4ChannelRecord*)calloc(MAX_GROUP_CHANNELS, sizeof(P4ChannelRecord));
        if (!records) {
            printf("Meck: loadChannels: alloc failed\n");
            return false;
        }
        int count = 0;

        if (!_store->loadChannels(records, MAX_GROUP_CHANNELS, count)) {
            free(records);
            return false;
        }

        // Apply loaded channels via setChannel (computes hashes)
        int loaded = 0;
        for (int i = 0; i < MAX_GROUP_CHANNELS; i++) {
            if (records[i].active && records[i].name[0] != '\0') {
                ChannelDetails ch;
                memset(&ch, 0, sizeof(ch));
                strncpy(ch.name, records[i].name, sizeof(ch.name) - 1);
                memcpy(ch.channel.secret, records[i].secret, 32);
                strncpy(ch.scope_name, records[i].scope_name, sizeof(ch.scope_name) - 1);
                ch.scope_name[sizeof(ch.scope_name) - 1] = '\0';
                setChannel(i, ch);
                loaded++;
            }
        }
        free(records);
        printf("Meck: loaded %d channels from store\n", loaded);
        return (loaded > 0);
    }

    // Save prefs to P4DataStore (NVS + SD backup)
    void savePrefs() {
        if (_store && _prefs) {
            _store->savePrefs(*_prefs);
        }
    }

    // ---- Advert copies for the app's Share Contact (CMD_SHARE_CONTACT, 16) ----
    //
    // BaseChatMesh::onAdvertRecv calls putBlobByKey with the raw advert of
    // every valid advert heard, and shareContactZeroHop reads it back with
    // getBlobByKey (upstream stores these through its DataStore). Receive
    // callbacks here must not do SD I/O, so putBlobByKey only queues the copy
    // (a newer advert from the same node replaces its pending copy) and
    // applyPendingAdvertSaves(), called from meck_task's loop like the
    // channel-message save queue, writes them to /sdcard/meshcore/adverts via
    // P4DataStore. getBlobByKey checks the queue first so a share straight
    // after an advert uses the newest copy. Producer and consumer both run
    // on meck_task, so no lock is needed.
    static constexpr int ADVERT_SAVE_QUEUE_SIZE = 8;
    struct PendingAdvertSave {
        uint8_t key[8];      // public key prefix, as the file name
        uint8_t len;
        uint8_t data[255];   // upstream: max 255-byte blob
    };
    PendingAdvertSave _advert_saves[ADVERT_SAVE_QUEUE_SIZE];
    int _advert_save_count = 0;

    bool putBlobByKey(const uint8_t key[], int key_len, const uint8_t src_buf[], int len) override {
        if (!src_buf || len <= 0 || len > 255 || key_len < 8) return false;
        int slot = -1;
        for (int i = 0; i < _advert_save_count; i++) {
            if (memcmp(_advert_saves[i].key, key, 8) == 0) { slot = i; break; }
        }
        if (slot < 0) {
            if (_advert_save_count == ADVERT_SAVE_QUEUE_SIZE) {
                // full: drop the oldest pending copy (that node keeps its
                // previous file, if any)
                memmove(&_advert_saves[0], &_advert_saves[1],
                        sizeof(_advert_saves[0]) * (ADVERT_SAVE_QUEUE_SIZE - 1));
                _advert_save_count--;
                printf("Meck: advert save queue full, dropping oldest pending copy\n");
            }
            slot = _advert_save_count++;
            memcpy(_advert_saves[slot].key, key, 8);
        }
        _advert_saves[slot].len = (uint8_t)len;
        memcpy(_advert_saves[slot].data, src_buf, len);
        return true;
    }

    int getBlobByKey(const uint8_t key[], int key_len, uint8_t dest_buf[]) override {
        if (key_len < 8) return 0;
        for (int i = 0; i < _advert_save_count; i++) {
            if (memcmp(_advert_saves[i].key, key, 8) == 0) {
                memcpy(dest_buf, _advert_saves[i].data, _advert_saves[i].len);
                return _advert_saves[i].len;
            }
        }
        return _store ? _store->getAdvertBlob(key, key_len, dest_buf) : 0;
    }

    // Write the queued advert copies to SD. Called from meck_task's loop.
    void applyPendingAdvertSaves() {
        if (_advert_save_count == 0) return;
        for (int i = 0; i < _advert_save_count; i++) {
            if (_store) {
                _store->putAdvertBlob(_advert_saves[i].key, 8,
                                      _advert_saves[i].data, _advert_saves[i].len);
            }
        }
        _advert_save_count = 0;
    }

    // ---- Contact persistence ----

    // Schedule a deferred contact save (3s delay to batch rapid adds)
    void scheduleLazyContactSave() {
        _contacts_save_pending = true;
        _contacts_save_at = millis() + 3000;
    }

    // Save all contacts to NVS via P4DataStore
    void saveContactsToStore() {
        if (!_store) return;
        int n = getNumContacts();
        if (n == 0) {
            // Save empty set to clear old data
            _store->saveContacts(nullptr, 0);
            return;
        }

        P4DataStore::ContactRecord* records =
            (P4DataStore::ContactRecord*)malloc(sizeof(P4DataStore::ContactRecord) * n);
        if (!records) {
            printf("Meck: saveContacts malloc failed\n");
            return;
        }

        int saved = 0;
        for (int i = 0; i < n; i++) {
            ContactInfo ci;
            if (!getContactByIdx(i, ci)) continue;
            P4DataStore::ContactRecord& r = records[saved];
            memcpy(r.pub_key, ci.id.pub_key, PUB_KEY_SIZE);
            strncpy(r.name, ci.name, sizeof(r.name) - 1);
            r.name[sizeof(r.name) - 1] = '\0';
            r.type = ci.type;
            r.flags = ci.flags;
            r.gps_lat = ci.gps_lat;
            r.gps_lon = ci.gps_lon;
            r.lastmod = ci.lastmod;
            r.last_advert_timestamp = ci.last_advert_timestamp;
            saved++;
        }

        _store->saveContacts(records, saved);
        free(records);
        printf("Meck: %d contacts saved to NVS\n", saved);
    }

    // Load contacts from NVS at startup
    void loadContactsFromStore() {
        if (!_store) return;

        // Allocate in PSRAM heap. MAX_CONTACTS * sizeof(ContactRecord) is ~126KB,
        // which would overflow any reasonable task stack.
        P4DataStore::ContactRecord* records = (P4DataStore::ContactRecord*)
            heap_caps_malloc(sizeof(P4DataStore::ContactRecord) * MAX_CONTACTS,
                             MALLOC_CAP_SPIRAM);
        if (!records) {
            printf("Meck: loadContactsFromStore malloc failed\n");
            return;
        }
        int count = _store->loadContacts(records, MAX_CONTACTS);
        if (count == 0) { free(records); return; }

        int loaded = 0;
        for (int i = 0; i < count; i++) {
            ContactInfo ci;
            memset(&ci, 0, sizeof(ci));
            memcpy(ci.id.pub_key, records[i].pub_key, PUB_KEY_SIZE);
            strncpy(ci.name, records[i].name, sizeof(ci.name) - 1);
            ci.name[sizeof(ci.name) - 1] = '\0';
            ci.type = records[i].type;
            ci.flags = records[i].flags;
            ci.out_path_len = OUT_PATH_UNKNOWN;  // paths are transient
            ci.shared_secret_valid = false;
            ci.gps_lat = records[i].gps_lat;
            ci.gps_lon = records[i].gps_lon;
            ci.lastmod = records[i].lastmod;
            ci.last_advert_timestamp = records[i].last_advert_timestamp;
            ci.sync_since = 0;
            if (addContact(ci)) loaded++;
        }
        free(records);
        printf("Meck: %d contacts loaded from NVS\n", loaded);
    }

    // ---- Channel message persistence (load from SD on boot) ----
    //
    // For each channel, opens /sdcard/meshcore/messages/ch_<idx>.bin and
    // loads up to P4_MSG_PER_CHANNEL most recent records into the in-RAM
    // ring. The file may have grown beyond the ring size; only the tail
    // is loaded. Sets _msg_count_ch and _msg_newest_ch to match.
    void loadMessagesFromStore() {
        if (!_store) return;

        // First boot of the identity-keyed layout: remove any legacy
        // slot-keyed ch_<N>.bin files (one-time, NVS-flagged inside).
        _store->purgeLegacySlotMessageFiles(MAX_GROUP_CHANNELS);

        // Buffer for one channel's tail. ~160KB on stack would overflow,
        // so allocate from PSRAM heap (we already have plenty there).
        size_t buf_size = P4_MSG_PER_CHANNEL * sizeof(P4MsgFileRecord);
        P4MsgFileRecord* buf = (P4MsgFileRecord*)heap_caps_malloc(buf_size, MALLOC_CAP_SPIRAM);
        // Parallel offsets array so each loaded record knows where it
        // lives on disk — needed for future in-place rewrites of heard_count
        // when echoes arrive (though in practice loaded records won't see
        // echoes since the recent-outgoing ring is rebuilt at boot).
        uint32_t* offs = (uint32_t*)heap_caps_malloc(
            P4_MSG_PER_CHANNEL * sizeof(uint32_t), MALLOC_CAP_SPIRAM);
        if (!buf || !offs) {
            printf("Meck: loadMessagesFromStore malloc failed\n");
            if (buf) free(buf);
            if (offs) free(offs);
            return;
        }

        int total_loaded = 0;
        for (uint8_t ch = 0; ch < MAX_GROUP_CHANNELS; ch++) {
            P4ChannelMessage* ring = _msgs_ch[ch];
            if (!ring) continue;

            // History files are keyed by channel identity. Empty slots have
            // no channel and therefore no file.
            uint32_t ident = channelIdentAt(ch);
            if (ident == 0) continue;

            int n = _store->loadChannelMessageTail(
                ident,
                P4_MSG_FILE_MAGIC, P4_MSG_FILE_VERSION,
                (uint16_t)sizeof(P4MsgFileRecord),
                buf, offs, P4_MSG_PER_CHANNEL);
            if (n <= 0) continue;

            // Records are in chronological order (oldest first). Copy into
            // the ring at indices 0..n-1; newest sits at index n-1.
            xSemaphoreTake(_mutex, portMAX_DELAY);
            for (int i = 0; i < n; i++) {
                P4ChannelMessage& m = ring[i];
                m.timestamp = buf[i].timestamp;
                // Slot is authoritative: the stored channel_idx byte may
                // predate a table reshuffle.
                m.channel_idx = ch;
                m.path_len = buf[i].path_len;
                m.scope_idx = 0;  // region scope is session-only, not stored on SD
                // heard_count restored from schema v2 (or zero on a v1
                // record, since v1's byte at this offset was reserved zero).
                m.heard_count = buf[i].heard_count;
                m.valid = (buf[i].flags & 0x01) != 0;
                m.file_offset = offs[i];
                memcpy(m.text, buf[i].text, P4_MSG_TEXT_LEN);
                m.text[P4_MSG_TEXT_LEN - 1] = '\0';
            }
            _msg_count_ch[ch]  = n;
            _msg_newest_ch[ch] = n - 1;
            _msg_dirty = true;
            xSemaphoreGive(_mutex);
            total_loaded += n;
        }

        free(buf);
        free(offs);
        printf("Meck: loadMessagesFromStore — %d total messages loaded across %d channels\n",
               total_loaded, MAX_GROUP_CHANNELS);
    }

    // Clear a slot's in-RAM message ring and repopulate it from the store
    // for whichever channel now occupies the slot. Called after an external
    // rewrite of the channel table (companion CMD_SET_CHANNEL): history is
    // keyed by channel identity, so the new occupant's own history -- if it
    // has any -- follows it into the slot instead of the slot inheriting
    // the previous occupant's ring. Per-channel body mirrors
    // loadMessagesFromStore.
    void reloadChannelSlot(uint8_t idx) {
        if (idx >= MAX_GROUP_CHANNELS) return;
        P4ChannelMessage* ring = _msgs_ch[idx];
        if (!ring) return;

        xSemaphoreTake(_mutex, portMAX_DELAY);
        memset(ring, 0, P4_MSG_PER_CHANNEL * sizeof(P4ChannelMessage));
        _msg_count_ch[idx]  = 0;
        _msg_newest_ch[idx] = -1;
        _msg_unread_ch[idx] = 0;
        xSemaphoreGive(_mutex);
        _msg_dirty = true;

        uint32_t ident = channelIdentAt(idx);
        if (ident == 0 || !_store) return;

        P4MsgFileRecord* buf = (P4MsgFileRecord*)heap_caps_malloc(
            P4_MSG_PER_CHANNEL * sizeof(P4MsgFileRecord), MALLOC_CAP_SPIRAM);
        uint32_t* offs = (uint32_t*)heap_caps_malloc(
            P4_MSG_PER_CHANNEL * sizeof(uint32_t), MALLOC_CAP_SPIRAM);
        if (!buf || !offs) {
            if (buf)  free(buf);
            if (offs) free(offs);
            return;
        }
        int n = _store->loadChannelMessageTail(
            ident, P4_MSG_FILE_MAGIC, P4_MSG_FILE_VERSION,
            (uint16_t)sizeof(P4MsgFileRecord), buf, offs, P4_MSG_PER_CHANNEL);
        if (n > 0) {
            xSemaphoreTake(_mutex, portMAX_DELAY);
            for (int i = 0; i < n; i++) {
                P4ChannelMessage& m = ring[i];
                m.timestamp   = buf[i].timestamp;
                m.channel_idx = idx;  // slot is authoritative
                m.path_len    = buf[i].path_len;
                m.heard_count = buf[i].heard_count;
                m.valid       = (buf[i].flags & 0x01) != 0;
                m.file_offset = offs[i];
                memcpy(m.text, buf[i].text, P4_MSG_TEXT_LEN);
                m.text[P4_MSG_TEXT_LEN - 1] = '\0';
            }
            _msg_count_ch[idx]  = n;
            _msg_newest_ch[idx] = n - 1;
            xSemaphoreGive(_mutex);
        }
        free(buf);
        free(offs);
        printf("Meck: reloadChannelSlot %u -> %d messages (ident %08x)\n",
               (unsigned)idx, n > 0 ? n : 0, (unsigned)ident);
    }

    // ---- Accessors ----

    const char* getNodeName() const { return _prefs ? _prefs->node_name : "NONAME"; }
    P4NodePrefs* getNodePrefs() { return _prefs; }

    // ---- Region scope recognition (display only, session only) ----
    // Ported from Meck (T-Deck) / Meck Watch. A scoped flood carries a one-way
    // transport code -- an HMAC over the payload keyed by the scope key -- so
    // a region can only be recognised by trying candidate keys against the
    // packet. Candidates, in order: the receiving channel's own scope, the
    // device default scope, the other channels' scopes, then the fixed
    // SCOPE_NAMES list shared with the other Meck firmwares (keys computed
    // once on first use). The result is a one-byte marker on the message,
    // never persisted:
    //   0                      no scope information (unscoped, or loaded from SD)
    //   1..SCOPE_COUNT         SCOPE_NAMES[marker - 1]
    //   SCOPE_MK_DEFAULT       the device default scope (name read at display time)
    //   SCOPE_MK_CHANNEL | i   channel i's own scope (name read at display time)
    //   SCOPE_MK_UNKNOWN       scoped, but not one of the known regions
    static const uint8_t SCOPE_COUNT      = 28;
    static const uint8_t SCOPE_MK_DEFAULT = 0x40;
    static const uint8_t SCOPE_MK_CHANNEL = 0x80;   // OR'd with the channel index (< 0x40)
    static const uint8_t SCOPE_MK_UNKNOWN = 0xFE;
    static constexpr const char* SCOPE_NAMES[SCOPE_COUNT] = {
        "au",
        "au-nsw", "au-vic", "au-act", "au-sa", "au-wa", "au-tas", "au-nt", "au-qld",
        "au-nsw-syd", "au-nsw-bhs", "au-nsw-hun", "au-nsw-ntl", "au-nsw-wol",
        "au-nsw-cw", "au-nsw-wsi", "au-nsw-syd-iwc",
        "au-vic-mel", "au-vic-east", "au-vic-north", "au-vic-west",
        "au-act-cbr",
        "au-tas-hob",
        "au-qld-bne",
        "au-wa-per", "au-wa-fre", "au-wa-buy",
        "au-hume"
    };

    // Which scope a received packet was sent under, as a marker (see above).
    uint8_t resolveScopeMarker(const mesh::Packet* pkt, uint8_t ch_idx) {
        if (!pkt || !pkt->hasTransportCodes()) return 0;
        const uint16_t code = pkt->transport_codes[0];
        TransportKey k;
        ChannelDetails ch;
        // 1. the receiving channel's own scope
        if (ch_idx < MAX_GROUP_CHANNELS && getChannel(ch_idx, ch) && ch.scope_name[0] != '\0' &&
            deriveScopeKey(ch.scope_name, k.key) && k.calcTransportCode(pkt) == code) {
            return (uint8_t)(SCOPE_MK_CHANNEL | ch_idx);
        }
        // 2. the device default scope
        if (_prefs && _prefs->default_scope_name[0] != '\0' &&
            deriveScopeKey(_prefs->default_scope_name, k.key) && k.calcTransportCode(pkt) == code) {
            return SCOPE_MK_DEFAULT;
        }
        // 3. the other channels' scopes
        for (uint8_t i = 0; i < MAX_GROUP_CHANNELS; i++) {
            if (i == ch_idx) continue;
            if (getChannel(i, ch) && ch.name[0] != '\0' && ch.scope_name[0] != '\0' &&
                deriveScopeKey(ch.scope_name, k.key) && k.calcTransportCode(pkt) == code) {
                return (uint8_t)(SCOPE_MK_CHANNEL | i);
            }
        }
        // 4. the shared fixed list
        if (!_scope_keys_ready) initScopeKeys();
        for (uint8_t i = 0; i < SCOPE_COUNT; i++) {
            if (_scope_keys[i].calcTransportCode(pkt) == code) return (uint8_t)(i + 1);
        }
        return SCOPE_MK_UNKNOWN;
    }

    // Marker for a message we send on channel ch_idx: its own scope if set,
    // else the device default if set, else 0 (unscoped).
    uint8_t scopeMarkerForSend(uint8_t ch_idx) {
        ChannelDetails ch;
        if (ch_idx < MAX_GROUP_CHANNELS && getChannel(ch_idx, ch) && ch.scope_name[0] != '\0') {
            return (uint8_t)(SCOPE_MK_CHANNEL | ch_idx);
        }
        if (_prefs && _prefs->default_scope_name[0] != '\0') return SCOPE_MK_DEFAULT;
        return 0;
    }

    // Label for a marker. Returns false when there is nothing to show
    // (marker 0, or a device/channel scope that has since been cleared).
    bool getScopeLabel(uint8_t marker, char* out, size_t out_len) {
        if (!out || out_len == 0) return false;
        out[0] = '\0';
        if (marker == 0) return false;
        if (marker == SCOPE_MK_UNKNOWN) { snprintf(out, out_len, "(reg unknown)"); return true; }
        if (marker == SCOPE_MK_DEFAULT) {
            if (_prefs && _prefs->default_scope_name[0] != '\0') {
                snprintf(out, out_len, "%s", _prefs->default_scope_name);
                return true;
            }
            return false;
        }
        if (marker & SCOPE_MK_CHANNEL) {
            ChannelDetails ch;
            uint8_t i = marker & 0x3F;
            if (getChannel(i, ch) && ch.scope_name[0] != '\0') {
                snprintf(out, out_len, "%s", ch.scope_name);
                return true;
            }
            return false;
        }
        if (marker >= 1 && marker <= SCOPE_COUNT) {
            snprintf(out, out_len, "%s", SCOPE_NAMES[marker - 1]);
            return true;
        }
        return false;
    }

    // ---- Contact flag mutation ----
    //
    // BaseChatMesh::addContact() appends a new slot — it does NOT upsert by
    // pubkey. To mutate an existing contact we must removeContact() first,
    // then addContact() the modified copy. The contact ends up at the tail
    // of the table (entries after it shift down by one); for our use case
    // (favourite toggle) the change in row order is acceptable.
    //
    // Pair with scheduleLazyContactSave so the change makes it to NVS within
    // ~3 s.
    bool setContactFlags(int idx, uint8_t new_flags) {
        ContactInfo ci;
        if (!getContactByIdx(idx, ci)) return false;
        if (ci.flags == new_flags) return true;          // no-op
        ci.flags = new_flags;

        if (!removeContact(ci)) {
            printf("Meck: setContactFlags removeContact failed for '%s'\n",
                   ci.name);
            return false;
        }
        if (!addContact(ci)) {
            // Should be impossible — we just freed a slot. But if it does
            // happen the contact is now lost from the table; warn loudly.
            printf("Meck: setContactFlags addContact failed for '%s' "
                   "(contact lost!)\n", ci.name);
            return false;
        }

        scheduleLazyContactSave();
        printf("Meck: contact '%s' flags = 0x%02X\n", ci.name, new_flags);
        return true;
    }

    // Convenience: flip bit 0 (favourite) for a contact by table index.
    bool toggleContactFavourite(int idx) {
        ContactInfo ci;
        if (!getContactByIdx(idx, ci)) return false;
        return setContactFlags(idx, ci.flags ^ 0x01);
    }

    // Delete a contact from the in-memory table by index. Persists via the
    // lazy-save queue. Useful for clearing duplicates that were created by
    // earlier (broken) toggleContactFavourite paths.
    bool deleteContactByIdx(int idx) {
        ContactInfo ci;
        if (!getContactByIdx(idx, ci)) return false;
        if (!removeContact(ci)) {
            printf("Meck: deleteContactByIdx failed for '%s'\n", ci.name);
            return false;
        }
        scheduleLazyContactSave();
        printf("Meck: deleted contact '%s'\n", ci.name);
        return true;
    }

    // Empty the in-RAM contact table in one step (BaseChatMesh::resetContacts
    // is protected). Used by the Settings > Experimental Features purge; the
    // caller persists the empty set and restarts the device.
    void purgeAllContacts() { resetContacts(); }
    P4DataStore* getDataStore() { return _store; }

    // ---- Region scope helpers ----

    // Derive a 16-byte scope key from a region name (e.g. "au-nsw").
    // Keys for the fixed SCOPE_NAMES list, derived on first use.
    TransportKey _scope_keys[SCOPE_COUNT];
    bool _scope_keys_ready = false;
    void initScopeKeys() {
        for (uint8_t i = 0; i < SCOPE_COUNT; i++) {
            deriveScopeKey(SCOPE_NAMES[i], _scope_keys[i].key);
        }
        _scope_keys_ready = true;
    }

    // Prepends '#' and takes SHA-256, mirroring upstream MyMesh::deriveScopeKey
    // / TransportKeyStore::getAutoKeyFor. Writes the first 16 bytes of the
    // hash into keyOut. Returns true if name is non-empty and key was derived.
    bool deriveScopeKey(const char* scopeName, uint8_t keyOut[16]) {
        if (!scopeName || scopeName[0] == '\0') {
            memset(keyOut, 0, 16);
            return false;
        }
        char tmp[32];
        snprintf(tmp, sizeof(tmp), "#%s", scopeName);
        uint8_t hash[32];
        mbedtls_sha256((const uint8_t*)tmp, strlen(tmp), hash, 0);
        memcpy(keyOut, hash, 16);
        return true;
    }

    // Look up per-channel scope name by GroupChannel secret match.
    // Returns nullptr if no scope set for that channel.
    const char* getChannelScopeName(const mesh::GroupChannel& channel) {
        static char _scope_buf[31];
        ChannelDetails ch;
        for (uint8_t i = 0; i < MAX_GROUP_CHANNELS; i++) {
            if (getChannel(i, ch) && ch.name[0] != '\0') {
                if (memcmp(ch.channel.secret, channel.secret,
                           sizeof(channel.secret)) == 0) {
                    strncpy(_scope_buf, ch.scope_name, sizeof(_scope_buf) - 1);
                    _scope_buf[sizeof(_scope_buf) - 1] = '\0';
                    return _scope_buf;
                }
            }
        }
        return nullptr;
    }

protected:
    void sendFloodScoped(const ContactInfo& recipient, mesh::Packet* pkt,
                         uint32_t delay_millis = 0) override {
        TransportKey scope;
        memcpy(scope.key, _prefs->default_scope_key, sizeof(scope.key));
        sendFloodWithScope(scope, pkt, delay_millis);
    }

    void sendFloodScoped(const mesh::GroupChannel& channel, mesh::Packet* pkt,
                         uint32_t delay_millis = 0) override {
#if MECK_BLE_GARMIN
        // Capture the payload fingerprint for the watch's repeat tracking
        if (pkt->payload_len >= P4_SENT_FINGERPRINT_SIZE) {
            P4SentTrack* t = &_sent_track[_sent_track_idx];
            memcpy(t->fingerprint, pkt->payload, P4_SENT_FINGERPRINT_SIZE);
            t->repeat_count = 0;
            t->echo_count = 0;
            t->echo_bph = 0;
            t->sent_millis = millis();
            t->active = true;
            _sent_track_idx = (_sent_track_idx + 1) % P4_SENT_TRACK_SIZE;
        }
#endif
        TransportKey scope;
        const char* ch_scope = getChannelScopeName(channel);
        if (ch_scope && ch_scope[0]) {
            TransportKeyStore tempStore;
            char tmp[32];
            snprintf(tmp, sizeof(tmp), "#%s", ch_scope);
            tempStore.getAutoKeyFor(0, tmp, scope);
        } else {
            memcpy(scope.key, _prefs->default_scope_key, sizeof(scope.key));
        }
        sendFloodWithScope(scope, pkt, delay_millis);
    }

private:
    void sendFloodWithScope(const TransportKey& scope, mesh::Packet* pkt,
                            uint32_t delay_millis) {
        if (scope.isNull()) {
            sendFlood(pkt, delay_millis, getPathHashSize());
        } else {
            uint16_t codes[2];
            codes[0] = scope.calcTransportCode(pkt);
            codes[1] = 0;
            sendFlood(pkt, codes, delay_millis, getPathHashSize());
        }
    }

public:
    // ---- Thread-safe accessors for LVGL UI ----

    bool isMessageDirty() {
        bool d = _msg_dirty;
        _msg_dirty = false;
        return d;
    }

    bool isRecentDirty() {
        bool d = _recent_dirty;
        _recent_dirty = false;
        return d;
    }

    int getUnreadCount(int ch = -1) const {
        if (ch >= 0 && ch < MAX_GROUP_CHANNELS) return _msg_unread_ch[ch];
        int total = 0;
        for (int i = 0; i < MAX_GROUP_CHANNELS; i++) total += _msg_unread_ch[i];
        return total;
    }
    void clearUnread(int ch = -1) {
        if (ch >= 0 && ch < MAX_GROUP_CHANNELS) { _msg_unread_ch[ch] = 0; return; }
        memset((void*)_msg_unread_ch, 0, sizeof(_msg_unread_ch));
    }

    // Inject a synthetic message into a channel ring (e.g. completed picture).
    // Called from the LVGL/drain task, not from the radio callback.
    void injectChannelMessage(uint8_t ch_idx, const char *text, uint32_t ts = 0) {
        if (ch_idx >= MAX_GROUP_CHANNELS) return;
        if (ts == 0) ts = (uint32_t)(esp_timer_get_time() / 1000000ULL);
        xSemaphoreTake(_mutex, portMAX_DELAY);
        P4ChannelMessage* ring = _msgs_ch[ch_idx];
        if (ring) {
            _msg_newest_ch[ch_idx] = (_msg_newest_ch[ch_idx] + 1) % P4_MSG_PER_CHANNEL;
            P4ChannelMessage& m = ring[_msg_newest_ch[ch_idx]];
            m.timestamp = ts;
            m.channel_idx = ch_idx;
            m.path_len = 0;
            m.heard_count = 0;
            m.valid = true;
            m.file_offset = 0;
            m.scope_idx = 0;  // DMs: region scope not tracked
            m.msg_path_hash_size = 0;
            m.msg_path_hash_count = 0;
            m.echo_hash_size = 0;
            m.echo_hash_count = 0;
            strncpy(m.text, text, P4_MSG_TEXT_LEN - 1);
            m.text[P4_MSG_TEXT_LEN - 1] = '\0';
            if (_msg_count_ch[ch_idx] < P4_MSG_PER_CHANNEL) _msg_count_ch[ch_idx]++;
            // Note: do NOT increment _msg_unread_ch here. This method is
            // used for outgoing messages from the companion app, which
            // should not trigger notification tones or unread badges.
            _msg_dirty = true;
        }
        xSemaphoreGive(_mutex);
    }

    // Copy up to max_count messages of a channel, newest first, skipping the
    // newest `skip` valid messages (for paging back through history).
    int getMessages(P4ChannelMessage* dest, int max_count, uint8_t channel_idx, int skip = 0) {
        if (channel_idx >= MAX_GROUP_CHANNELS) return 0;
        P4ChannelMessage* ring = _msgs_ch[channel_idx];
        if (!ring) return 0;

        xSemaphoreTake(_mutex, portMAX_DELAY);
        int newest = _msg_newest_ch[channel_idx];
        int count  = _msg_count_ch[channel_idx];
        int out = 0;
        int seen = 0;
        for (int i = 0; i < count && out < max_count; i++) {
            int idx = (newest - i + P4_MSG_PER_CHANNEL) % P4_MSG_PER_CHANNEL;
            if (!ring[idx].valid) continue;
            if (seen++ < skip) continue;
            dest[out++] = ring[idx];
        }
        xSemaphoreGive(_mutex);
        return out;
    }

    // Number of valid messages held in a channel's ring.
    int getMessageCount(uint8_t channel_idx) {
        if (channel_idx >= MAX_GROUP_CHANNELS) return 0;
        P4ChannelMessage* ring = _msgs_ch[channel_idx];
        if (!ring) return 0;
        xSemaphoreTake(_mutex, portMAX_DELAY);
        int newest = _msg_newest_ch[channel_idx];
        int count  = _msg_count_ch[channel_idx];
        int n = 0;
        for (int i = 0; i < count; i++) {
            int idx = (newest - i + P4_MSG_PER_CHANNEL) % P4_MSG_PER_CHANNEL;
            if (ring[idx].valid) n++;
        }
        xSemaphoreGive(_mutex);
        return n;
    }

    // Clear one channel's stored message history: the in-RAM ring, its
    // unread count, and its history file on SD (keyed by channel identity,
    // as deleteChannel does). The channel itself is untouched. Pending
    // persist requests for the cleared slots are skipped by the drain's
    // timestamp check (see meck_app.cpp).
    void clearChannelHistory(uint8_t idx) {
        if (idx >= MAX_GROUP_CHANNELS) return;
        uint32_t ident = channelIdentAt(idx);
        xSemaphoreTake(_mutex, portMAX_DELAY);
        if (_msgs_ch[idx]) {
            memset(_msgs_ch[idx], 0, P4_MSG_PER_CHANNEL * sizeof(P4ChannelMessage));
        }
        _msg_count_ch[idx]  = 0;
        _msg_newest_ch[idx] = -1;
        _msg_unread_ch[idx] = 0;
        xSemaphoreGive(_mutex);
        if (_store && ident) {
            _store->deleteChannelMessageFile(ident);
        }
        printf("clearChannelHistory: channel %u cleared\n", (unsigned)idx);
    }

    int getRecentHeard(P4RecentHeard* dest, int max_count) {
        xSemaphoreTake(_mutex, portMAX_DELAY);
        int out = 0;
        for (int i = 0; i < P4_RECENT_HEARD_SIZE && out < max_count; i++) {
            int idx = (_recent_newest - i + P4_RECENT_HEARD_SIZE) % P4_RECENT_HEARD_SIZE;
            if (!_recent[idx].valid) continue;
            dest[out++] = _recent[idx];
        }
        xSemaphoreGive(_mutex);
        return out;
    }

    // =====================================================================
    // Discover support (repeaters-only, mirroring Meck T-Deck Pro behaviour)
    // ---------------------------------------------------------------------
    // The Discover screen surfaces nearby repeaters from the same _recent[]
    // ring the Last Heard list reads, filtered to ADV_TYPE_REPEATER. No
    // separate "active scan" buffer is needed — adverts are received
    // passively and the ring already de-dupes by pubkey on each
    // onAdvertRecv. The screen's Rescan button calls sendDiscoveryProbe()
    // below, which floods a self-advert; repeaters that hear it will
    // typically not re-advert in response (MeshCore repeaters advert on
    // their own schedule), but it announces our presence so subsequent
    // peer-initiated traffic includes us as a known node, and it gives
    // the user a clear "I did something" affordance.
    // =====================================================================

    // Returns only entries whose advert type is REPEATER (ADV_TYPE_REPEATER
    // == 2). Sort order matches getRecentHeard: newest first via the
    // _recent_newest cursor walk.
    int getRecentRepeaters(P4RecentHeard* dest, int max_count) {
        xSemaphoreTake(_mutex, portMAX_DELAY);
        int out = 0;
        for (int i = 0; i < P4_RECENT_HEARD_SIZE && out < max_count; i++) {
            int idx = (_recent_newest - i + P4_RECENT_HEARD_SIZE) % P4_RECENT_HEARD_SIZE;
            if (!_recent[idx].valid) continue;
            if (_recent[idx].adv_type != 2 /* ADV_TYPE_REPEATER */) continue;
            dest[out++] = _recent[idx];
        }
        xSemaphoreGive(_mutex);
        return out;
    }

    // O(N) scan of the contact table looking for a matching pub_key.
    // Used by the Discover screen to draw "[+]" against entries already
    // in the local contact list. Returns true on first match.
    //
    // Compares the full 32-byte key, not the 4-byte prefix — the prefix
    // can collide between unrelated nodes and would produce false "[+]"
    // markers on the Discover screen.
    bool hasContactWithPubKey(const uint8_t* pub_key) {
        int n = getNumContacts();
        for (int i = 0; i < n; i++) {
            ContactInfo ci;
            if (!getContactByIdx(i, ci)) continue;
            if (memcmp(ci.id.pub_key, pub_key, PUB_KEY_SIZE) == 0) return true;
        }
        return false;
    }

    // Build a ContactInfo from a previously-heard advert snapshot and
    // append it to the contact table. Returns true on success.
    //
    // Notes:
    //  - shared_secret is left uncomputed (shared_secret_valid=false).
    //    The first encrypted exchange will compute and cache it on
    //    demand via the standard BaseChatMesh path.
    //  - out_path_len is OUT_PATH_UNKNOWN so the first DM to the contact
    //    will fall back to flood routing until a path return arrives.
    //  - flags = 0 (no favourite). The user can toggle that later from
    //    the contact detail screen.
    //  - last_advert_timestamp is taken from the snapshot so the contact
    //    appears at the appropriate position in "recently heard" sorts.
    //  - addContact() is the appropriate API: it appends if a free slot
    //    exists. Mirrors the same call path loadContactsFromStore uses.
    bool addContactFromRecent(const P4RecentHeard& r) {
        if (hasContactWithPubKey(r.pub_key)) return true;  // already in
        ContactInfo ci;
        memset(&ci, 0, sizeof(ci));
        memcpy(ci.id.pub_key, r.pub_key, PUB_KEY_SIZE);
        strncpy(ci.name, r.name, sizeof(ci.name) - 1);
        ci.name[sizeof(ci.name) - 1] = '\0';
        ci.type = r.adv_type;
        ci.flags = 0;
        ci.out_path_len = OUT_PATH_UNKNOWN;
        ci.shared_secret_valid = false;
        ci.gps_lat = 0;
        ci.gps_lon = 0;
        ci.lastmod = r.timestamp;
        ci.last_advert_timestamp = r.timestamp;
        ci.sync_since = 0;
        if (!addContact(ci)) {
            printf("Meck: addContactFromRecent: addContact failed "
                   "(table full?) for '%s'\n", r.name);
            return false;
        }
        scheduleLazyContactSave();
        printf("Meck: added contact from heard advert '%s' [%02X%02X%02X%02X]\n",
               ci.name, ci.id.pub_key[0], ci.id.pub_key[1],
               ci.id.pub_key[2], ci.id.pub_key[3]);
        return true;
    }

    // Same as addContactFromRecent but takes a DiscoveredNode (the
    // active-scan equivalent of P4RecentHeard). DiscoveredNode doesn't
    // carry a timestamp — we use the current RTC time for lastmod and
    // last_advert_timestamp since we *just* heard the advert.
    bool addContactFromDiscovered(const DiscoveredNode& d) {
        if (hasContactWithPubKey(d.pub_key)) return true;
        ContactInfo ci;
        memset(&ci, 0, sizeof(ci));
        memcpy(ci.id.pub_key, d.pub_key, PUB_KEY_SIZE);
        strncpy(ci.name, d.name, sizeof(ci.name) - 1);
        ci.name[sizeof(ci.name) - 1] = '\0';
        ci.type = d.adv_type;
        ci.flags = 0;
        ci.out_path_len = OUT_PATH_UNKNOWN;
        ci.shared_secret_valid = false;
        ci.gps_lat = 0;
        ci.gps_lon = 0;
        uint32_t now_ts = _rtc_ref.getCurrentTime();
        ci.lastmod = now_ts;
        ci.last_advert_timestamp = now_ts;
        ci.sync_since = 0;
        if (!addContact(ci)) {
            printf("Meck: addContactFromDiscovered: addContact failed "
                   "(table full?) for '%s'\n", d.name);
            return false;
        }
        scheduleLazyContactSave();
        printf("Meck: added contact from discovery '%s' [%02X%02X%02X%02X]\n",
               ci.name, ci.id.pub_key[0], ci.id.pub_key[1],
               ci.id.pub_key[2], ci.id.pub_key[3]);
        return true;
    }

    // ---- Active Discovery API ----
    //
    // startDiscovery() is the active scan. It:
    //   1. Clears the _discovered[] ring.
    //   2. Pre-seeds it with our cached _recent[] entries (marked snr_x4=0
    //      so the UI shows them as hop-count cached rather than fresh).
    //   3. Transmits a zero-hop self-advert (path_len=0, ROUTE_TYPE_DIRECT)
    //      via sendDirect(adv, nullptr, 0) — this asks for replies from any
    //      neighbour with zero-hop response enabled.
    //   4. Sets _discovery_active for P4_DISCOVERY_WINDOW_MS; during that
    //      window onControlDataRecv adds tag-validated DISCOVER_RESP
    //      replies to _discovered[]. Passive adverts are not listed.
    //
    // Per the MeshCore wiki "set advert.interval {minutes}" CLI command,
    // a repeater only sends a zero-hop response advert if its operator has
    // set that interval > 0. Many repeaters default to 0 (Switzerland docs
    // call out that explicitly). So a "no response" outcome is normal and
    // doesn't necessarily mean nothing's there — operators have to opt in.
    void startDiscovery() {
        if (!_prefs) return;
        xSemaphoreTake(_mutex, portMAX_DELAY);
        memset(_discovered, 0, sizeof(_discovered));
        _discovered_count = 0;

        _discovery_active = true;
        _discovery_start_ms = millis();
        _discovery_dirty = true;
        xSemaphoreGive(_mutex);

        // PAYLOAD_TYPE_CONTROL (0x0B) DISCOVER_REQ. Wire format
        // (matches upstream Meck MyMesh.cpp:3539-3565 — the published
        // DeepWiki bit numbering is misleading, the upstream source
        // is canonical):
        //
        //   [0]: flags = 0x80
        //         upper nibble 0x8 = DISCOVER_REQ subtype, lower
        //         nibble = prefix_only flag (0 = full 32-byte pubkey
        //         in response, 1 = 8-byte prefix only).
        //   [1]: type_filter = (1 << ADV_TYPE_REPEATER) | (1 << ADV_TYPE_ROOM)
        //         = (1 << 2) | (1 << 3) = 0x0C.
        //         CRITICAL: the bit position is the literal ADV_TYPE_*
        //         value (chat=1 → bit 1, repeater=2 → bit 2, room=3
        //         → bit 3, sensor=4 → bit 4), NOT 0-indexed. This is
        //         the same convention as our shouldAutoAddContactType
        //         bits and as upstream's AUTO_ADD_REPEATER (1 << 2).
        //         Setting type_filter=0x02 (bit 1) means "I want chat
        //         nodes only", and a repeater receiving such a REQ
        //         silently drops it.
        //   [2..5]: tag (uint32 LE) — random per-scan correlation ID.
        //           Upstream uses RNG range [1, 0xFFFFFFFF) so we
        //           never emit tag=0.
        //   [6..9]: since (uint32 LE) — zero. Marked optional in the
        //           docs but upstream firmware sends it; older
        //           repeaters may require the fixed 10-byte length.
        _discovery_tag = (uint32_t)getRNG()->nextInt(1, 0x7FFFFFFF);
        uint8_t ctl_payload[10];
        ctl_payload[0] = 0x80;  // DISCOVER_REQ, prefix_only=0
        ctl_payload[1] = (1u << 2) | (1u << 3);  // repeaters + rooms
        memcpy(&ctl_payload[2], &_discovery_tag, 4);
        uint32_t since = 0;
        memcpy(&ctl_payload[6], &since, 4);

        mesh::Packet* pkt = createControlData(ctl_payload, sizeof(ctl_payload));
        if (pkt) {
            sendZeroHop(pkt);
            printf("Meck: discovery started — DISCOVER_REQ tag=%08X, "
                   "type_filter=0x%02X (repeaters+rooms), "
                   "%d cached pre-seeded, %d ms window\n",
                   (unsigned)_discovery_tag, (unsigned)ctl_payload[1],
                   _discovered_count, (int)P4_DISCOVERY_WINDOW_MS);
        } else {
            printf("Meck: discovery — createControlData failed, pool full?\n");
        }
    }

    void stopDiscovery() {
        if (_discovery_active) {
            _discovery_active = false;
            _discovery_dirty = true;
        }
    }

    bool isDiscoveryActive() const {
        if (!_discovery_active) return false;
        // Belt-and-braces — loop() flips this off when the window
        // expires, but UI consumers reading without waiting for loop()
        // tick still get a correct answer.
        return (millis() - _discovery_start_ms) < P4_DISCOVERY_WINDOW_MS;
    }

    int getDiscoveredCount() const { return _discovered_count; }

    const DiscoveredNode& getDiscovered(int i) const {
        // Caller must check getDiscoveredCount() first. Returning by ref
        // to match the T-Deck pattern in DiscoveryScreen.h.
        return _discovered[i];
    }

    // Returns true if the UI should redraw (any change since last poll).
    // Resets the dirty flag.
    bool consumeDiscoveryDirty() {
        if (!_discovery_dirty) return false;
        _discovery_dirty = false;
        return true;
    }

    // Backwards-compat shim. Older call sites referenced sendDiscoveryProbe
    // (a flood advert with no follow-up). Forward to the new active scan
    // so existing UI buttons keep working — same semantic intent, better
    // implementation.
    void sendDiscoveryProbe() { startDiscovery(); }

    // Write back the on-disk file offset for a freshly-appended message
    // record. Called by the save-queue drain after appendChannelMessageRecord
    // returns the position where it placed the bytes. The expected_timestamp
    // guards against the rare race where the ring slot has been overwritten
    // by a newer message between queue and drain — if the timestamps don't
    // match, we silently skip rather than clobber the new entry's offset.
    bool setMessageFileOffset(uint8_t channel_idx, int ring_idx,
                               uint32_t expected_timestamp, uint32_t file_offset) {
        if (channel_idx >= MAX_GROUP_CHANNELS) return false;
        if (ring_idx < 0 || ring_idx >= P4_MSG_PER_CHANNEL) return false;
        P4ChannelMessage* ring = _msgs_ch[channel_idx];
        if (!ring) return false;
        bool ok = false;
        xSemaphoreTake(_mutex, portMAX_DELAY);
        P4ChannelMessage& m = ring[ring_idx];
        if (m.valid && m.timestamp == expected_timestamp) {
            m.file_offset = file_offset;
            ok = true;
        }
        xSemaphoreGive(_mutex);
        return ok;
    }

    // Snapshot a ring slot's current state into both an on-disk record and
    // the slot's file_offset. Called by the save-queue drain so it sees the
    // latest in-memory state (including any heard_count or file_offset
    // changes made between enqueue and drain), rather than trusting the
    // possibly-stale copy captured at enqueue time.
    //
    // expected_timestamp guards against ring-slot reuse: if the slot has
    // been overwritten by a newer message with a different timestamp, the
    // snapshot fails and the caller skips this drain entry.
    //
    // Returns true if the slot is valid and timestamp matches.
    bool buildMessageRecordSnapshot(uint8_t channel_idx, int ring_idx,
                                     uint32_t expected_timestamp,
                                     P4MsgFileRecord* out_rec,
                                     uint32_t* out_file_offset) {
        if (!out_rec || !out_file_offset) return false;
        if (channel_idx >= MAX_GROUP_CHANNELS) return false;
        if (ring_idx < 0 || ring_idx >= P4_MSG_PER_CHANNEL) return false;
        P4ChannelMessage* ring = _msgs_ch[channel_idx];
        if (!ring) return false;
        bool ok = false;
        xSemaphoreTake(_mutex, portMAX_DELAY);
        P4ChannelMessage& m = ring[ring_idx];
        if (m.valid && m.timestamp == expected_timestamp) {
            memset(out_rec, 0, sizeof(*out_rec));
            out_rec->timestamp    = m.timestamp;
            out_rec->dm_peer_hash = 0;                        // reserved
            out_rec->channel_idx  = m.channel_idx;
            out_rec->path_len     = m.path_len;
            out_rec->snr_x4       = 0;                        // reserved (schema v3+)
            out_rec->flags        = m.valid ? 0x01 : 0x00;
            out_rec->heard_count  = m.heard_count;
            // out_rec->path[] left zeroed (reserved for schema v3)
            memcpy(out_rec->text, m.text, P4_MSG_TEXT_LEN);
            *out_file_offset = m.file_offset;
            ok = true;
        }
        xSemaphoreGive(_mutex);
        return ok;
    }

    const mesh::LocalIdentity& getIdentity() const { return self_id; }

    // Record an outgoing send so isOurOwnEcho can match flood echoes.
    // Called from the companion handler after sendGroupMessage succeeds.
    void recordOutgoingSend(uint32_t ts, uint8_t ch_idx) {
        _recent_outgoing_ts[_recent_outgoing_idx] = ts;
        _recent_outgoing_ch[_recent_outgoing_idx] = ch_idx;
        _recent_outgoing_idx = (_recent_outgoing_idx + 1) % RECENT_OUTGOING_RING;
    }

    // Look up a cached advert path by pub_key prefix (7 bytes).
    // Returns nullptr if not found.
    const P4AdvertPath* lookupAdvertPath(const uint8_t* pub_key) const {
        for (int i = 0; i < P4_ADVERT_PATH_TABLE_SIZE; i++) {
            if (_advert_paths[i].recv_timestamp != 0 &&
                memcmp(_advert_paths[i].pubkey_prefix, pub_key,
                       sizeof(_advert_paths[i].pubkey_prefix)) == 0) {
                return &_advert_paths[i];
            }
        }
        return nullptr;
    }
    bool isClockSynced() const {
        // Mirrors the SYNC_THRESHOLD computation in onAdvertRecv:
        // build epoch minus 7 days. Self-maintaining.
        return _rtc_ref.getCurrentTime() > (P4RTCClock::compileTimeEpoch() - 7U * 86400U);
    }

protected:
    // ---- BaseChatMesh pure virtual overrides ----

    // Dispatcher RX hook: fires for every raw packet received over the radio,
    // before parsing and before the hasSeen() duplicate filter. The companion
    // app uses this stream (PUSH_CODE_LOG_RX_DATA) to detect repeats of its
    // own sent messages and render "Heard X Repeats" with repeater identity
    // (from the packet path), SNR, and hop count. This is the same mechanism
    // stock MeshCore companion firmware uses.
    void logRxRaw(float snr, float rssi, const uint8_t raw[], int len) override {
#if CONFIG_MECK_LORAFISH
        // LoRaGotchi: every received packet is a radio sample for the pet.
        lorafish_last_rssi = rssi;
        lorafish_last_snr = snr;
        lorafish_last_rf_ms = millis();
        lorafish_rf_sample_seq++;
        lorafish_lock();
        lorafish_rf_stats_record(millis(), raw, len);   // mesh weather counts (RAM only)
        lorafish_unlock();
#endif
        meck_companion_push_rx_log((int8_t)(snr * 4), (int8_t)rssi, raw, len);
    }

    // Dispatcher RX hook: fires for every parsed packet, before the duplicate
    // filter. Fills the Rx Log ring (ported from Meck's MyMesh::logRx).
    void logRx(mesh::Packet* pkt, int len, float score) override {
        (void)score;
        if (_rxlog == nullptr) return;
        P4RxLogEntry e;
        memset(&e, 0, sizeof(e));
        e.timestamp = getRTCClock()->getCurrentTime();
        e.header    = pkt->header;
        e.path_len  = pkt->path_len;
        e.size      = (uint16_t)len;
        e.snr       = pkt->_snr;
        e.payload0  = (pkt->payload_len > 0) ? pkt->payload[0] : 0;
        e.payload1  = (pkt->payload_len > 1) ? pkt->payload[1] : 0;
        pkt->calculatePacketHash(e.hash);
        uint16_t pbl = pkt->getPathByteLen();
        if (pbl > MAX_PATH_SIZE) pbl = MAX_PATH_SIZE;
        memcpy(e.path, pkt->path, pbl);
        // channel_name / text stay empty here; attached by
        // onChannelMessageRecv() for decryptable channel messages.
        xSemaphoreTake(_rxlog_mutex, portMAX_DELAY);
        _rxlog[_rxlog_head] = e;
        _rxlog_head = (_rxlog_head + 1) % P4_RXLOG_SIZE;
        if (_rxlog_count < P4_RXLOG_SIZE) _rxlog_count++;
        _rxlog_seq++;
        xSemaphoreGive(_rxlog_mutex);
    }

    void onChannelMessageRecv(const mesh::GroupChannel& channel, mesh::Packet* pkt,
                               uint32_t timestamp, const char* text) override {
        uint8_t ch_idx = findChannelIdx(channel);

        // Rx Log: attach the decoded text + channel name to the matching
        // captured entry, found by packet hash. logRx() ran first and stored
        // the header fields.
        if (_rxlog != nullptr && text) {
            uint8_t h[MAX_HASH_SIZE];
            pkt->calculatePacketHash(h);
            ChannelDetails cd;
            const char* cname = getChannel(ch_idx, cd) ? cd.name : "";
            xSemaphoreTake(_rxlog_mutex, portMAX_DELAY);
            int oldest = (_rxlog_head - _rxlog_count + P4_RXLOG_SIZE) % P4_RXLOG_SIZE;
            for (int n = _rxlog_count - 1; n >= 0; n--) {
                P4RxLogEntry& e = _rxlog[(oldest + n) % P4_RXLOG_SIZE];
                if (e.text[0] == 0 && memcmp(e.hash, h, MAX_HASH_SIZE) == 0) {
                    // Cut on a whole UTF-8 character so the label never gets
                    // half of a multi-byte character at the end.
                    size_t full = strlen(text);
                    size_t tl = (full < sizeof(e.text) - 1) ? full : sizeof(e.text) - 1;
                    if (tl < full) {
                        while (tl > 0 && ((uint8_t)text[tl] & 0xC0) == 0x80) tl--;
                    }
                    memcpy(e.text, text, tl);
                    e.text[tl] = '\0';
                    strncpy(e.channel_name, cname, sizeof(e.channel_name) - 1);
                    e.channel_name[sizeof(e.channel_name) - 1] = '\0';
                    _rxlog_seq++;
                    break;
                }
            }
            xSemaphoreGive(_rxlog_mutex);
        }

        // Self-echo dedup: if this is our own packet bouncing back via flood,
        // don't store in ring (we already wrote a local-echo entry at send time).
        // Update that entry's heard_count so we accumulate a "heard by N repeaters"
        // indicator as additional repeaters re-flood the same packet.
        if (isOurOwnEcho(timestamp, ch_idx)) {
            uint8_t real_path_len = pkt->isRouteFlood() ? pkt->path_len : 0xFE;
            // Debug: lets you confirm in serial whether a sent packet bounced
            // back through any repeaters at all, and via how many hops. If
            // nothing prints in the seconds after a send, no repeater in
            // earshot picked it up.
            printf("Meck: heard own echo ch[%d] ts=%u path_len=0x%02X flood=%d\n",
                   (int)ch_idx, (unsigned)timestamp, (unsigned)real_path_len,
                   (int)pkt->isRouteFlood());
            xSemaphoreTake(_mutex, portMAX_DELAY);
            P4ChannelMessage* ring = (ch_idx < MAX_GROUP_CHANNELS) ? _msgs_ch[ch_idx] : nullptr;
            P4ChannelMessage saved_copy;
            int matched_idx = -1;
            if (ring) {
                int newest = _msg_newest_ch[ch_idx];
                int count  = _msg_count_ch[ch_idx];
                for (int i = 0; i < count; i++) {
                    int idx = (newest + P4_MSG_PER_CHANNEL - i) % P4_MSG_PER_CHANNEL;
                    P4ChannelMessage& existing = ring[idx];
                    if (existing.valid && existing.timestamp == timestamp) {
                        // First echo: capture real path_len. Subsequent
                        // echoes don't overwrite — we keep the first echo's
                        // path as representative.
                        if (existing.path_len == 0) {
                            existing.path_len = real_path_len;
                        }
                        // Every echo from a distinct repeater bumps the
                        // heard counter. Saturate at 255 so we never wrap.
                        if (existing.heard_count < 0xFF) {
                            existing.heard_count++;
                        }
                        // Capture the first-hop hash from this echo's path.
                        // This identifies the repeater nearest to us that
                        // forwarded our packet. Store up to 8 distinct sources.
                        uint8_t ehsz = pkt->getPathHashSize();
                        uint8_t ehcnt = pkt->getPathHashCount();
                        if (ehcnt > 0 && existing.echo_hash_count < 8 &&
                            (existing.echo_hash_count + 1) * ehsz <= sizeof(existing.echo_hashes)) {
                            existing.echo_hash_size = ehsz;
                            memcpy(&existing.echo_hashes[existing.echo_hash_count * ehsz],
                                   pkt->path, ehsz);
                            existing.echo_hash_count++;
                        }
                        printf("Meck:   heard_count now %u (file_offset=%u)\n",
                               (unsigned)existing.heard_count,
                               (unsigned)existing.file_offset);
                        _msg_dirty = true;
                        saved_copy = existing;
                        matched_idx = idx;
                        break;
                    }
                }
            }
            xSemaphoreGive(_mutex);

            // Queue an in-place rewrite. The drain sees file_offset != 0 on
            // the captured copy and seeks to that offset rather than
            // appending a duplicate. If file_offset is still 0 (initial
            // append hasn't drained yet), the drain coalesces and the
            // single eventual append captures the updated heard_count.
            if (matched_idx >= 0) {
                meck_request_save_message(ch_idx, matched_idx, &saved_copy);
            }

            // Device-side heard_count is updated above for the on-screen
            // "Heard X Repeats" display. The companion app learns about
            // echoes via logRxRaw() (PUSH_CODE_LOG_RX_DATA), which streams
            // every raw RX packet to the app for its own repeat analysis.
            // Do NOT push the echo as a channel message here (the app would
            // render it as a duplicate incoming message).
            return;
        }

        uint8_t path_len = pkt->isRouteFlood() ? pkt->path_len : 0xFF;

        printf("Meck: channel[%d] msg: %s\n", ch_idx, text);

        // Intercept picture chunk messages [PD:...] — stash for assembly
        // but do NOT store in the channel message ring. The drain function
        // injects a single [PIC:path] message when all chunks arrive.
        if (text && strncmp(text, "[PD:", 4) == 0) {
            // Stash raw chunk in pending ring for LVGL task to process
            xSemaphoreTake(_mutex, portMAX_DELAY);
            PendingPicChunk& pc = _pending_pic_chunk[_pending_pic_head];
            pc.valid = true;
            pc.channel_idx = ch_idx;
            strncpy(pc.text, text, sizeof(pc.text) - 1);
            pc.text[sizeof(pc.text) - 1] = '\0';
            pc.sender[0] = '\0';
            _pending_pic_head = (_pending_pic_head + 1) % P4_PENDING_PIC_RING;
            if (_pending_pic_count < P4_PENDING_PIC_RING)
                _pending_pic_count++;
            else
                _pending_pic_tail = (_pending_pic_tail + 1) % P4_PENDING_PIC_RING;
            xSemaphoreGive(_mutex);
            printf("Meck: channel[%d] pic chunk stashed (suppressed from ring)\n", ch_idx);
            return;  // do NOT store in message ring
        }

        // Per-channel notification preference: on a channel set to "Mentions"
        // (channel_notif == 1), a message only counts as unread when it tags
        // this node. The tone trigger in MeckUI fires on an unread increase,
        // so skipping the increment silences the alert as well. "All" (0) and
        // "None" (2) are untouched here. The message is stored in the ring
        // either way -- only the unread badge is gated, never history.
        //
        // Both tag forms are matched, case-insensitively: the MeshCore
        // companion app emits "@[node name]" with brackets, while a device
        // typed by hand may produce the plain "@nodename".
        bool suppress_unread = false;
        if (_prefs && ch_idx < MAX_GROUP_CHANNELS &&
            _prefs->channel_notif[ch_idx] == 1) {
            suppress_unread = true;  // suppress unless a mention is found
            if (_prefs->node_name[0] != '\0' && text) {
                char tag_plain[36];
                char tag_bracket[38];
                snprintf(tag_plain, sizeof(tag_plain), "@%s", _prefs->node_name);
                snprintf(tag_bracket, sizeof(tag_bracket), "@[%s]", _prefs->node_name);
                size_t len_plain   = strlen(tag_plain);
                size_t len_bracket = strlen(tag_bracket);
                for (const char* p = text; *p; p++) {
                    if (strncasecmp(p, tag_bracket, len_bracket) == 0 ||
                        strncasecmp(p, tag_plain, len_plain) == 0) {
                        suppress_unread = false;  // mentioned -- notify
                        break;
                    }
                }
            }
        }

        xSemaphoreTake(_mutex, portMAX_DELAY);
        P4ChannelMessage* ring = (ch_idx < MAX_GROUP_CHANNELS) ? _msgs_ch[ch_idx] : nullptr;
        P4ChannelMessage saved_copy;
        int wrote_idx = -1;
        if (ring) {
            _msg_newest_ch[ch_idx] = (_msg_newest_ch[ch_idx] + 1) % P4_MSG_PER_CHANNEL;
            P4ChannelMessage& m = ring[_msg_newest_ch[ch_idx]];
            m.timestamp = timestamp;
            m.channel_idx = ch_idx;
            m.path_len = path_len;
            m.heard_count = 0;  // unused for incoming, but keep deterministic
            m.valid = true;
            m.file_offset = 0;  // queue drain sets this after initial append
            // Capture path hashes from packet for path view
            m.msg_path_hash_size = pkt->getPathHashSize();
            m.msg_path_hash_count = pkt->getPathHashCount();
            if (m.msg_path_hash_count > 16) m.msg_path_hash_count = 16;
            uint8_t pb = m.msg_path_hash_count * m.msg_path_hash_size;
            if (pb > sizeof(m.msg_path_hashes)) pb = sizeof(m.msg_path_hashes);
            memcpy(m.msg_path_hashes, pkt->path, pb);
            // Region scope of the sender (display only, session only)
            m.scope_idx = resolveScopeMarker(pkt, ch_idx);
            // Clear echo fields (incoming messages don't have echoes)
            m.echo_hash_size = 0;
            m.echo_hash_count = 0;
            strncpy(m.text, text, P4_MSG_TEXT_LEN - 1);
            m.text[P4_MSG_TEXT_LEN - 1] = '\0';
            if (_msg_count_ch[ch_idx] < P4_MSG_PER_CHANNEL) _msg_count_ch[ch_idx]++;
            if (!suppress_unread) _msg_unread_ch[ch_idx]++;
            _msg_dirty = true;
            saved_copy = m;
            wrote_idx = _msg_newest_ch[ch_idx];
        }
        xSemaphoreGive(_mutex);

        // Queue the SD save outside the mutex (deferred to meck_task)
        if (wrote_idx >= 0) {
            meck_request_save_message(ch_idx, wrote_idx, &saved_copy);
        }

        // Push to companion app (both BLE and WiFi).
        {
        uint8_t pl = pkt->isRouteFlood() ? pkt->path_len : 0xFF;
        int8_t snr4 = (int8_t)(pkt->getSNR() * 4);
        // Region marker and hop bytes: used only for the Garmin watch's frame
        uint8_t scope_marker = (wrote_idx >= 0) ? saved_copy.scope_idx
                                                : resolveScopeMarker(pkt, ch_idx);
        uint8_t path_bytes = pkt->isRouteFlood() ? (uint8_t)pkt->getPathByteLen() : 0;
        meck_companion_push_channel_msg(ch_idx, pl, timestamp, snr4,
                                        scope_marker, pkt->path, path_bytes, text);
        }
#if CONFIG_MECK_LORAFISH
        loRaFishOnMessage();   // the pet reacts to every received message
#endif
    }

#if CONFIG_MECK_LORAFISH
    // ---- LoRaGotchi DX visits (Meck-P4 LoRaGotchi build) ----
    // Ported from Meck Watch's fish build (MyMesh.cpp there), which took them
    // from LoRagotchi-DX's MyMesh.cpp (MIT, see lorafish/NOTICE.md). Called
    // on meck_task; each one holds the fish lock while it uses the DX state.
public:
    // LEG1 egg adoption and LFG1 DX visit messages: handled here and kept out
    // of the inbox and the app. Returns true when the text was one of them.
    bool loRaFishHandleText(const ContactInfo& from, const char* text) {
        if (!text) return false;
        if (strncmp(text,"LEG1|",5)==0) {
            char reply[80]={};
            lorafish_lock();
            const bool answer = loragotchiEggMessage(from.id.pub_key,text,reply,sizeof(reply)) && reply[0];
            lorafish_unlock();
            if (answer) {
                uint32_t hash=0,timeout=0;
                sendMessage(from,getRTCClock()->getCurrentTime(),0,reply,hash,timeout);
            }
            return true;
        }
        if (strncmp(text,"LFG1|",5)!=0) return false;
        lorafish_lock();
        loRaFishHandleVisitText(from, text);
        lorafish_unlock();
        return true;
    }

    int sendLoRaFishCommit(const ContactInfo& destination) {
        if ((!loragotchiDXHome.pending && !loragotchiDXHome.committing) ||
            !loragotchiDXHome.destinationKnown ||
            memcmp(destination.id.pub_key, loragotchiDXHome.destinationKey, 32))
            return MSG_SEND_FAILED;
        const char* payload = loRaFishCommitFrame.forVisit(destination.id.pub_key,
            loragotchiDXHome.txid, loragotchiDXHome.fishid);
        if (!payload) return MSG_SEND_FAILED;
        if (!loRaFishQueueReady()) return MSG_SEND_FAILED;
        uint32_t ack = 0, timeout = 0;
        int result = sendMessage(destination, getRTCClock()->getCurrentTime(),
            loragotchiDXVisit.attempts, payload, ack, timeout);
        loragotchiDXVisit.sent(millis(), timeout, loRaFishRandom(), result >= 0);
        if (result >= 0 && !loragotchiDXHome.committing) {
            loragotchiDXHome.pending = false;
            loragotchiDXHome.committing = true;
            loragotchiDXSave();
        }
        return result;
    }

    bool loRaFishQueueReady() const {
        // Conservative local backpressure: don't add retries behind any queued
        // TX, or while a packet is on-air. Shared MeshCore queue/radio policy
        // is untouched. getOutboundCount(0xFFFFFFFF) counts every queued packet.
        return _mgr->getOutboundCount(0xFFFFFFFF) == 0 && _radio->isInRecvMode() && !_radio->isReceiving();
    }

    bool loRaFishTxPending() const {
        // Incoming traffic blocks a new send, but must not extend a response window.
        return _mgr->getOutboundCount(0xFFFFFFFF) != 0 || !_radio->isInRecvMode();
    }

    uint32_t loRaFishRandom() {
        uint32_t value;
        getRNG()->random(reinterpret_cast<uint8_t*>(&value), sizeof(value));
        return value;
    }

    void trackLoRaFishRequest(const char* request, uint32_t timeout) {
        loragotchiDXVisit.begin(LoRaFishVisit::Request, millis());
        strncpy(loragotchiDXVisit.request, request, sizeof(loragotchiDXVisit.request)-1);
        loragotchiDXVisit.request[sizeof(loragotchiDXVisit.request)-1] = 0;
        loragotchiDXVisit.sent(millis(), timeout, loRaFishRandom(), true);
    }

    bool recallLoRaFish() {
        if ((!loragotchiDXHome.committing && !loragotchiDXHome.away) ||
            !loragotchiDXHome.destinationKnown) return false;
        if (loragotchiDXVisit.phase != LoRaFishVisit::Recall)
            loragotchiDXVisit.begin(LoRaFishVisit::Recall, millis());
        serviceLoRaFishVisit();
        return true;
    }

    void expireLoRaFishReservation() {
        if (loragotchiDXGuest.reserved && !loragotchiDXGuest.present &&
            loragotchiDXGuestReturn.status == LoRaFishGuestReturn::Idle &&
            LoRaFishTiming::reached(millis(), loragotchiDXReservation.due)) {
            loragotchiDXGuest.reserved = false;
            // Keep this peer/transaction as a cancellation tombstone until next intake.
            loragotchiDXReservation.expired = true;
            loragotchiDXSave();
        }
    }

    void serviceLoRaFishVisit() {
        expireLoRaFishReservation();
        if (!loragotchiDXHome.pending && !loragotchiDXHome.committing && !loragotchiDXHome.away) {
            if (loragotchiDXVisit.running()) loragotchiDXVisit.stop();
            return;
        }
        const uint32_t now = millis();
        if (!loragotchiDXVisit.running()) return;
        loragotchiDXVisit.observeTx(now, loRaFishTxPending());
        if (loragotchiDXVisit.exhausted(now)) {
            if (loragotchiDXHome.committing || loragotchiDXHome.away) {
                // A queued COMMIT may have arrived. Preserve identity and accept late
                // ARRIVED/RETURN; only explicit application confirmation ends the visit.
                loragotchiDXVisit.phase = LoRaFishVisit::Unconfirmed;
            } else {
                loragotchiDXHome.pending = false;
                loragotchiDXVisit.phase = LoRaFishVisit::NoReply;
                loragotchiDXSave();
            }
            return;
        }
        if (!loRaFishQueueReady() || !loragotchiDXVisit.ready(now)) return;
        auto* destination = loragotchiDXHome.destinationKnown ?
            lookupContactByPubKey(loragotchiDXHome.destinationKey, 32) : nullptr;
        if (!destination) return; // no fallback to a reordered contact; deadline still runs
        if (loragotchiDXVisit.phase == LoRaFishVisit::Commit) {
            sendLoRaFishCommit(*destination);
            return;
        }
        char recall[80];
        snprintf(recall, sizeof(recall), "LFG1|RECALL|%lu|%lu",
            (unsigned long)loragotchiDXHome.txid, (unsigned long)loragotchiDXHome.fishid);
        const char* payload = loragotchiDXVisit.phase == LoRaFishVisit::Request ?
            loragotchiDXVisit.request : recall;
        if (!payload[0]) return;
        uint32_t ack = 0, timeout = 0;
        int result = sendMessage(*destination, getRTCClock()->getCurrentTime(),
            loragotchiDXVisit.attempts, payload, ack, timeout);
        loragotchiDXVisit.sent(now, timeout, loRaFishRandom(), result >= 0);
    }

    bool acknowledgeLoRaFishGuestReturn(uint32_t hash) {
        if (!loragotchiDXGuestReturn.acknowledge(hash)) return false;
        loragotchiDXGuest.present = false;
        loragotchiDXGuest.reserved = false;
        loragotchiDXSave();
        return true;
    }

    bool acknowledgeLoRaFishArrival(uint32_t hash) {
        if (!loragotchiDXGuest.present || !loragotchiDXGuest.ownerKnown ||
            loragotchiDXGuestReturn.status != LoRaFishGuestReturn::Idle ||
            !loRaFishArrival.matches(loragotchiDXGuest.ownerKey,
                loragotchiDXGuest.txid, loragotchiDXGuest.fishid)) return false;
        if (!loRaFishArrival.acknowledge(hash)) return false;
        printf("[LFG1 PEER] ARRIVED transport ACK received\n");
        return true;
    }

    void serviceLoRaFishArrival() {
        if (!loRaFishArrival.active) return;
        if (!loragotchiDXGuest.present || !loragotchiDXGuest.ownerKnown ||
            loragotchiDXGuestReturn.status != LoRaFishGuestReturn::Idle ||
            !loRaFishArrival.matches(loragotchiDXGuest.ownerKey,
                loragotchiDXGuest.txid, loragotchiDXGuest.fishid)) {
            loRaFishArrival = LoRaFishArrival{};
            return;
        }
        auto& retry = loRaFishArrival.retry;
        if (!retry.running()) return;
        const uint32_t now = millis();
        retry.observeTx(now, loRaFishTxPending());
        if (retry.exhausted(now)) {
            retry.phase = LoRaFishVisit::Unconfirmed;
            printf("[LFG1 PEER] ARRIVED retry budget exhausted; visitor retained\n");
            return;
        }
        if (!retry.ready(now) || !loRaFishQueueReady()) return;
        auto* owner = lookupContactByPubKey(loRaFishArrival.ownerKey, 32);
        if (!owner) return;
        char reply[80];
        snprintf(reply, sizeof(reply), "LFG1|ARRIVED|%lu|%lu",
            (unsigned long)loRaFishArrival.txid, (unsigned long)loRaFishArrival.fishid);
        uint32_t hash = 0, timeout = 0;
        int result = sendMessage(*owner, getRTCClock()->getCurrentTime(), retry.attempts,
            reply, hash, timeout);
        loRaFishArrival.sent(hash, now, timeout, loRaFishRandom(), result >= 0);
        printf("[LFG1 PEER] ARRIVED TX result=%d attempt=%u\n", result, retry.attempts);
    }

    bool returnLoRaFishGuest() {
        if(!loragotchiDXGuest.ownerKnown || (!loragotchiDXGuest.present && !loragotchiDXGuest.reserved))return false;
        if(loragotchiDXGuestReturn.status==LoRaFishGuestReturn::Pending)return true;
        loRaFishArrival = LoRaFishArrival{};
        loragotchiDXGuestReturn.start(millis());return true;
    }

    void serviceLoRaFishGuestReturn() {
        if(!loragotchiDXGuestReturn.ready(millis()))return;
        uint32_t hash=0,timeout=0;
        bool success = false;
        auto* owner=lookupContactByPubKey(loragotchiDXGuest.ownerKey,32);
        if(owner) {
            char msg[80];snprintf(msg,sizeof(msg),"LFG1|RETURN|%lu|%lu|%c",
                (unsigned long)loragotchiDXGuest.txid,(unsigned long)loragotchiDXGuest.fishid,
                loragotchiDXLocalColorCapable?'C':'M');
            success = sendMessage(*owner,getRTCClock()->getCurrentTime(),
                loragotchiDXGuestReturn.attempts,msg,hash,timeout) >= 0;
        }
        loragotchiDXGuestReturn.sent(hash,millis(),timeout,success);
    }

    // LoRaGotchi Send advert menu: zero-hop, or flood as the Adverts home
    // page sends it (with position when position sharing is on).
    bool loRaFishAdvert(bool flood) {
        if (!_prefs) return false;
        mesh::Packet* pkt;
        if (_prefs->position_mode != 0 &&
            (_prefs->position_lat_e7 != 0 || _prefs->position_lon_e7 != 0)) {
            pkt = createSelfAdvert(_prefs->node_name,
                                   (double)_prefs->position_lat_e7 / 1e7,
                                   (double)_prefs->position_lon_e7 / 1e7);
        } else {
            pkt = createSelfAdvert(_prefs->node_name);
        }
        if (!pkt) return false;
        if (flood) sendFlood(pkt);
        else       sendZeroHop(pkt);
        return true;
    }

    // The fish's Phone pairing page shows the BLE PIN.
    uint32_t getBLEPin() const { return _prefs ? _prefs->ble_pin : 0; }

private:
    // LFG1 visit protocol (the LFG1 part of Meck Watch's MyMesh::queueMessage).
    void loRaFishHandleVisitText(const ContactInfo& from, const char* text) {
        expireLoRaFishReservation();
        unsigned long tx=0,fid=0;
        printf("[LFG1 PEER] RX from='%s' text=%s\n",from.name,text);

        const bool fromDestination=loragotchiDXHome.destinationKnown &&
            !memcmp(loragotchiDXHome.destinationKey,from.id.pub_key,32);
        if (strncmp(text,"LFG1|REQ|",9)==0) {
            unsigned st=2; char nm[24]="DX Fish";
            int n=sscanf(text+9,"%lu|%lu|%u|%23[^\n]",&tx,&fid,&st,nm);
            if(n>=3) {
                const bool sameTx=(loragotchiDXGuest.txid==tx && loragotchiDXGuest.fishid==fid &&
                    loragotchiDXGuest.ownerKnown && !memcmp(from.id.pub_key,loragotchiDXGuest.ownerKey,32));
                char reply[80];
                if(sameTx && (loragotchiDXReservation.expired || loragotchiDXGuestReturn.status!=LoRaFishGuestReturn::Idle)) {
                    if (!loragotchiDXReservation.expired && loragotchiDXGuestReturn.status != LoRaFishGuestReturn::Confirmed) return;
                    snprintf(reply,sizeof(reply),"LFG1|RETURN|%lu|%lu|%c%s",tx,fid,loragotchiDXLocalColorCapable?'C':'M',
                        loragotchiDXReservation.expired ? "|CANCEL1" : "");
                    uint32_t hash=0,timeout=0;sendMessage(from,getRTCClock()->getCurrentTime(),0,reply,hash,timeout);
                    return;
                }
                if((!loragotchiDXGuest.present && !loragotchiDXGuest.reserved) || sameTx) {
                    if(!sameTx) {
                        loragotchiDXGuest=LoRaGotchiDXGuestState{};
                        loragotchiDXGuestReturn=LoRaFishGuestReturn{};
                        loRaFishArrival=LoRaFishArrival{};
                        memcpy(loragotchiDXGuest.ownerKey,from.id.pub_key,32);loragotchiDXGuest.ownerKnown=true;
                        loragotchiDXGuest.txid=tx; loragotchiDXGuest.fishid=fid;
                        loragotchiDXGuest.stage=(uint8_t)(st>3 ? 3 : st); // wire value; stages are 0..3
                        strncpy(loragotchiDXGuest.guestName,nm,sizeof(loragotchiDXGuest.guestName)-1);
                        loragotchiDXGuest.guestName[sizeof(loragotchiDXGuest.guestName)-1]=0;
                        strncpy(loragotchiDXGuest.homeName,from.name,sizeof(loragotchiDXGuest.homeName)-1);
                        loragotchiDXGuest.homeName[sizeof(loragotchiDXGuest.homeName)-1]=0;
                        loragotchiDXGuest.reserved=true;
                        loragotchiDXReservation.start(millis());
                        loragotchiDXSave();
                    }
                    if (LORAGOTCHI_WATER_EDITION)
                        snprintf(reply,sizeof(reply),"LFG1|ACK|%lu|%lu|S1",tx,fid);
                    else
                        snprintf(reply,sizeof(reply),"LFG1|ACK|%lu|%lu",tx,fid);
                } else {
                    snprintf(reply,sizeof(reply),"LFG1|BUSY|%lu|%lu",tx,fid);
                }
                uint32_t ack=0,to=0;
                int r=sendMessage(from,getRTCClock()->getCurrentTime(),0,reply,ack,to);
                printf("[LFG1 PEER] %s TX result=%d\n", sameTx || (!loragotchiDXGuest.present && loragotchiDXGuest.reserved) ? "ACK" : "BUSY",r);
            }
        } else if (strncmp(text,"LFG1|ACK|",9)==0 && fromDestination &&
            sscanf(text+9,"%lu|%lu",&tx,&fid)==2 &&
            loragotchiDXHome.pending && !loragotchiDXVisit.exhausted(millis()) &&
            loragotchiDXVisit.phase!=LoRaFishVisit::Commit &&
            tx==loragotchiDXHome.txid && fid==loragotchiDXHome.fishid) {
            loragotchiDXAirFallback = false;   // Water edition: the local pet is never an Air animal
            loRaFishCommitFrame.prepare(from.id.pub_key, tx, fid,
                loragotchiDXLocalHasColorGenes, loragotchiDXLocalColorIndex,
                loragotchiDXLocalScalesColorIndex, loragotchiDXLocalEyesColorIndex,
                loragotchiDXLocalMonoPixelTint, loragotchiDXLocalMonoPanel,
                LORAGOTCHI_SPECIES_EDITION ? LoRaFishSpecies::wireSpecies(loragotchiDXLocalSpecies,text) : LoRaFishSpecies::TropicalFish,
                LoRaFishSpecies::acknowledged(text));
            // Duplicate acceptance cannot reset the retry budget or appearance.
            loragotchiDXVisit.begin(LoRaFishVisit::Commit, millis());
            int r=sendLoRaFishCommit(from);
            printf("[LFG1 PEER] COMMIT TX result=%d; waiting for ARRIVED\n",r);
        } else if (strncmp(text,"LFG1|ARRIVED|",13)==0 && fromDestination &&
                   sscanf(text+13,"%lu|%lu",&tx,&fid)==2 &&
                   loragotchiDXHome.committing && tx==loragotchiDXHome.txid && fid==loragotchiDXHome.fishid) {
            loragotchiDXHome.pending=false;
            loragotchiDXHome.committing=false;
            loragotchiDXHome.away=true;
            // A user recall already in flight must continue despite late ARRIVED.
            if (loragotchiDXVisit.phase != LoRaFishVisit::Recall) loragotchiDXVisit.stop();
            loragotchiDXHome.returned=false;
            strncpy(loragotchiDXHome.destinationName,from.name,sizeof(loragotchiDXHome.destinationName)-1);
            loragotchiDXHome.destinationName[sizeof(loragotchiDXHome.destinationName)-1]=0;
            loragotchiDXSave();
            printf("*** DX FISH CONFIRMED ARRIVED ***\n");
        } else if (strncmp(text,"LFG1|COMMIT|",12)==0 &&
               sscanf(text+12,"%lu|%lu",&tx,&fid)==2) {
            if((loragotchiDXGuest.reserved || loragotchiDXGuest.present || loragotchiDXReservation.expired ||
                loragotchiDXGuestReturn.status != LoRaFishGuestReturn::Idle) &&
               tx==loragotchiDXGuest.txid && fid==loragotchiDXGuest.fishid &&
               loragotchiDXGuest.ownerKnown && !memcmp(loragotchiDXGuest.ownerKey,from.id.pub_key,32)) {
                // Keep the completed transaction as a tombstone until a new visit.
                // A late COMMIT must replay RETURN, never resurrect the guest.
                if(loragotchiDXReservation.expired || loragotchiDXGuestReturn.status!=LoRaFishGuestReturn::Idle) {
                    if (!loragotchiDXReservation.expired && loragotchiDXGuestReturn.status != LoRaFishGuestReturn::Confirmed) return;
                    char returned[80];snprintf(returned,sizeof(returned),"LFG1|RETURN|%lu|%lu|%c%s",tx,fid,loragotchiDXLocalColorCapable?'C':'M',
                        loragotchiDXReservation.expired ? "|CANCEL1" : "");
                    uint32_t hash=0,timeout=0;sendMessage(from,getRTCClock()->getCurrentTime(),0,returned,hash,timeout);return;
                }
                uint16_t incomingSpecies=0; bool hasSpecies=false;
                if (!LoRaFishSpecies::extension(text,incomingSpecies,hasSpecies)) return;
                // First accepted metadata owns identity. Short/full duplicate retries
                // cannot downgrade or mutate it. Peer/key checks above still apply.
                // Wire value: store only registry IDs; unknown IDs render and breed as plain fish.
                if (!loragotchiDXGuest.present)
                  loragotchiDXGuest.species=LoRaFishSpecies::known(incomingSpecies)
                      ? incomingSpecies : (uint16_t)LoRaFishSpecies::TropicalFish;
                char colorMode='M'; unsigned bodyColor=0,scalesColor=0,eyesColor=0,monoPixelTint=0xFFFF;
                const int fields=sscanf(text+12,"%lu|%lu|%c|%u|%u|%u|%u",
                    &tx,&fid,&colorMode,&bodyColor,&scalesColor,&eyesColor,&monoPixelTint);
                if (fields>=7 || !loragotchiDXGuest.present) {
                    uint8_t hueBody=0, hueScales=0, hueEyes=0;
                    const bool hasHues=fields>=7 && LoRaFishColour::extension(
                        strstr(text,"|H1|"),hueBody,hueScales,hueEyes);
                    loragotchiDXGuest.colorCapable=(fields>=4 && colorMode=='C');
                    loragotchiDXGuest.color=(fields>=4 && bodyColor<=6) ? (uint8_t)bodyColor : 6;
                    loragotchiDXGuest.scalesColor=(fields>=5 && scalesColor<=6) ? (uint8_t)scalesColor : loragotchiDXGuest.color;
                    loragotchiDXGuest.eyesColor=(fields>=6 && eyesColor<=6) ? (uint8_t)eyesColor : loragotchiDXGuest.color;
                    loragotchiDXGuest.monoPixelTint=(fields>=7 && monoPixelTint<=0xFFFF) ? (uint16_t)monoPixelTint : 0xFFFF;
                    const char* panel=strstr(text, "|P1|"); unsigned panelValue=0;
                    if (panel && sscanf(panel, "|P1|%u", &panelValue)==1 && panelValue < 3)
                        loragotchiDXGuest.monoPanel=(uint8_t)panelValue;
                    else loragotchiDXGuest.monoPanel=0;
                    if (hasHues) {
                        loragotchiDXGuest.color=hueBody; loragotchiDXGuest.scalesColor=hueScales;
                        loragotchiDXGuest.eyesColor=hueEyes;
                    }
                }
                const bool firstArrival = !loragotchiDXGuest.present;
                loragotchiDXGuest.reserved=false;
                loragotchiDXGuest.present=true;
                loragotchiDXSave();
                if(firstArrival)
                    printf("*** DX FISH ARRIVED: %s from %s ***\n",loragotchiDXGuest.guestName,loragotchiDXGuest.homeName);
                else
                    printf("[LFG1 PEER] duplicate COMMIT; confirmation budget unchanged\n");

                // One bounded confirmation job per visit. Duplicate COMMITs cannot
                // restart its budget or bypass pacing, including after ACK/exhaustion.
                if (!loRaFishArrival.matches(from.id.pub_key, tx, fid))
                    loRaFishArrival.start(from.id.pub_key, tx, fid, millis());
                serviceLoRaFishArrival();
            }
        } else if (strncmp(text,"LFG1|BUSY|",10)==0 && fromDestination && loragotchiDXHome.pending &&
            loragotchiDXVisit.phase!=LoRaFishVisit::Commit &&
            sscanf(text+10,"%lu|%lu",&tx,&fid)==2 && tx==loragotchiDXHome.txid && fid==loragotchiDXHome.fishid) {
            loragotchiDXHome.pending=false; loragotchiDXHome.committing=false; loragotchiDXHome.away=false; loragotchiDXSave();
            loragotchiDXVisit.stop();
            printf("[LFG1 PEER] destination busy\n");
        } else if (strncmp(text,"LFG1|RECALL|",12)==0 &&
                   sscanf(text+12,"%lu|%lu",&tx,&fid)==2) {
            if(tx==loragotchiDXGuest.txid && fid==loragotchiDXGuest.fishid &&
                loragotchiDXGuest.ownerKnown && !memcmp(loragotchiDXGuest.ownerKey,from.id.pub_key,32)) {
                if(loragotchiDXGuest.reserved) {
                    loragotchiDXReservation.due=millis();expireLoRaFishReservation();
                }
                if(loragotchiDXGuest.present) returnLoRaFishGuest();
                else {
                    char reply[80];snprintf(reply,sizeof(reply),"LFG1|RETURN|%lu|%lu|%c%s",tx,fid,
                        loragotchiDXLocalColorCapable?'C':'M',loragotchiDXReservation.expired ? "|CANCEL1" : "");
                    uint32_t ack=0,to=0;sendMessage(from,getRTCClock()->getCurrentTime(),0,reply,ack,to);
                }
            }
        } else if (strncmp(text,"LFG1|RETURN|",12)==0 && fromDestination &&
                   (loragotchiDXHome.pending || loragotchiDXHome.committing || loragotchiDXHome.away) &&
                   sscanf(text+12,"%lu|%lu",&tx,&fid)==2 &&
                   tx==loragotchiDXHome.txid && fid==loragotchiDXHome.fishid) {
            char returnMode=0;
            const bool hasReturnMode=sscanf(text+12,"%lu|%lu|%c",&tx,&fid,&returnMode)==3;
            char cancelled[80];
            snprintf(cancelled,sizeof(cancelled),"LFG1|RETURN|%lu|%lu|%c|CANCEL1",tx,fid,returnMode);
            const bool cancelledReservation=hasReturnMode && strcmp(text,cancelled)==0;
            loragotchiDXReturnedFromMonochrome=!cancelledReservation && hasReturnMode && returnMode=='M';
            loragotchiDXHome.completedVisit = !cancelledReservation &&
                (loragotchiDXHome.committing || loragotchiDXHome.away);
            // Opt-in, backwards-compatible capability claim from the actual visit
            // destination, not inferred from its mutable display name or fish emoji.
            char communityReturn[80];
            snprintf(communityReturn,sizeof(communityReturn),"LFG1|RETURN|%lu|%lu|C|AQUARIUM1",tx,fid);
            loragotchiDXHome.communityVisit = loragotchiDXHome.completedVisit &&
                strcmp(text,communityReturn) == 0;
            loragotchiDXHome.pending=false; loragotchiDXHome.committing=false; loragotchiDXHome.away=false; loragotchiDXHome.returned=true; loragotchiDXSave();
            loragotchiDXVisit.stop();
            printf("*** DX FISH RETURNED HOME ***\n");
        }
    }

protected:   // the overrides below stay protected, as before
#endif  // CONFIG_MECK_LORAFISH

    void onMessageRecv(const ContactInfo& from, mesh::Packet* pkt,
                        uint32_t sender_timestamp, const char* text) override {
        // Real DM receive path. Stash the message into a small ring buffer
        // that the UI thread drains at its leisure via getPendingDM(). The
        // receive callback runs on the meck_task and must stay non-blocking
        // — anything that needs LVGL or SD writes belongs on the LVGL or
        // save-queue path, not here. The ring is just enough storage for
        // bursts during a busy mesh moment; older entries are dropped if
        // the UI hasn't kept up.
        //
        // path_len convention (matches upstream MyMesh::queueMessage):
        //   - flood route: actual hop count
        //   - direct route: 0xFF sentinel
        // So a UI reading path_len knows both whether the message came
        // directly (good signal of established direct path to that
        // contact) and, if not, how many hops it took.
        uint8_t path_len = 0xFF;
        float   snr      = 0.0f;
        if (pkt) {
            path_len = pkt->isRouteFlood() ? pkt->path_len : 0xFF;
            snr      = pkt->getSNR();
        }

        printf("Meck: DM from %s (ts=%u path=%u snr=%.1f): %s\n",
               from.name, (unsigned)sender_timestamp,
               (unsigned)path_len, (double)snr, text);

#if CONFIG_MECK_LORAFISH
        // LoRaGotchi egg (LEG1|...) and visit (LFG1|...) messages are handled
        // here and kept out of the inbox and the app, as in LoRagotchi-DX.
        if (loRaFishHandleText(from, text)) return;
#endif

        // Intercept channel share messages before they reach the DM ring.
        // Parse [MECK:CH]name|secret_hex, stash as a pending invite, and
        // replace the display text with a sanitised version.
        const char* display_text = text;
        char sanitised[64];
        if (text && strncmp(text, MECK_CH_PREFIX, MECK_CH_PREFIX_LEN) == 0) {
            const char* payload = text + MECK_CH_PREFIX_LEN;
            const char* sep = strchr(payload, '|');
            if (sep && (sep - payload) > 0 && (sep - payload) < 32) {
                char chName[32];
                int nameLen = sep - payload;
                memcpy(chName, payload, nameLen);
                chName[nameLen] = '\0';

                // Parse hex secret (32 hex chars = 16 bytes)
                const char* hexStr = sep + 1;
                int hexLen = strlen(hexStr);
                if (hexLen >= 32) {
                    uint8_t secret[16];
                    mesh::Utils::fromHex(secret, 16, hexStr);
                    addPendingInvite(chName, secret, from.name);
                    printf("Meck: channel invite from %s: '%s'\n", from.name, chName);
                }

                snprintf(sanitised, sizeof(sanitised), "Shared channel: %s", chName);
                display_text = sanitised;
            }
        }

        // Intercept VE3 voice envelope DMs. The actual voice data arrives
        // separately as PAYLOAD_TYPE_RAW_CUSTOM packets; this DM carries
        // the session metadata (ID, packet count, duration). Stash into
        // a pending ring for the LVGL task; sanitise the display text.
        if (text && strncmp(text, "VE3:", 4) == 0) {
            printf("Meck: VE3 envelope from %s: %s\n", from.name, text);
            // Stash into pending voice envelope ring
            xSemaphoreTake(_mutex, portMAX_DELAY);
            PendingVoiceEnvelope& ve = _pending_voice_env[_pending_voice_env_head];
            ve.valid = true;
            strncpy(ve.senderName, from.name, sizeof(ve.senderName) - 1);
            ve.senderName[sizeof(ve.senderName) - 1] = '\0';
            strncpy(ve.ve3Text, text, sizeof(ve.ve3Text) - 1);
            ve.ve3Text[sizeof(ve.ve3Text) - 1] = '\0';
            _pending_voice_env_head = (_pending_voice_env_head + 1) % P4_PENDING_VOICE_ENV_RING;
            if (_pending_voice_env_count < P4_PENDING_VOICE_ENV_RING) {
                _pending_voice_env_count++;
            } else {
                _pending_voice_env_tail = (_pending_voice_env_tail + 1) % P4_PENDING_VOICE_ENV_RING;
            }
            xSemaphoreGive(_mutex);

            snprintf(sanitised, sizeof(sanitised), "Voice message (%s)", from.name);
            display_text = sanitised;
        }

        xSemaphoreTake(_mutex, portMAX_DELAY);
        PendingDMRecv& slot = _pending_dm_recv[_pending_dm_head];
        slot.valid = true;
        slot.sender_timestamp = sender_timestamp;
        slot.recv_millis = millis();
        slot.path_len = path_len;
        slot.snr_x4 = (int8_t)(snr * 4.0f);
        memcpy(slot.from_pub_key, from.id.pub_key, PUB_KEY_SIZE);
        strncpy(slot.from_name, from.name, sizeof(slot.from_name) - 1);
        slot.from_name[sizeof(slot.from_name) - 1] = '\0';
        strncpy(slot.text, display_text, sizeof(slot.text) - 1);
        slot.text[sizeof(slot.text) - 1] = '\0';

        _pending_dm_head = (_pending_dm_head + 1) % P4_PENDING_DM_RING;
#if MECK_BLE_ENABLED
        _dm_seq_in = _dm_seq_in + 1;
#endif
        if (_pending_dm_count < P4_PENDING_DM_RING) {
            _pending_dm_count++;
        } else {
            // Ring full — head has wrapped past tail. Advance tail so the
            // oldest unread entry is dropped (not the just-arrived one);
            // this matches the channel-message ring-overwrite policy.
            _pending_dm_tail = (_pending_dm_tail + 1) % P4_PENDING_DM_RING;
#if MECK_BLE_ENABLED
            _dm_seq_out = _dm_seq_out + 1;   // the dropped one leaves the ring too
#endif
            printf("Meck: pending DM ring full, dropping oldest unread\n");
        }
        xSemaphoreGive(_mutex);

        // Push to companion app
        int8_t snr4 = (int8_t)(snr * 4.0f);
        meck_companion_push_contact_msg(from.id.pub_key, path_len, 0 /*TXT_TYPE_PLAIN*/,
                                         sender_timestamp, snr4, nullptr, 0, text);
#if CONFIG_MECK_LORAFISH
        loRaFishOnMessage();   // the pet reacts to every received message
        lorafish_note_dm((from.flags & 0x01) != 0);   // bedtime quiet: favourites keep their tone
#endif
    }

    // ---- onCommandDataRecv ----
    //
    // Fires when a TXT_TYPE_CLI_DATA packet arrives from a contact —
    // i.e. a CLI response from a repeater we sent a command to via
    // uiSendCliCommand. We don't have a tag to correlate the response
    // against (CLI replies don't carry one), so we use the simpler
    // model: if the sender is the active admin contact and we have a
    // CLI command pending, the text is a CLI response.
    //
    // The contact comparison is by pub_key prefix rather than struct
    // identity — the `from` reference here points into the live
    // contact table, but so does the result of getContactByIdx in
    // uiSendCliCommand. Comparing the first 4 bytes of pub_key is
    // cheap and matches upstream's matching style.
    //
    // Runs on the mesh task, so the LVGL-facing state push is via the
    // _pending_admin_cli ring (drained by the LVGL task).
    void onCommandDataRecv(const ContactInfo& from, mesh::Packet* pkt,
                            uint32_t sender_timestamp, const char* text) override {
        // Entry log — fires for every CLI text response we receive, before
        // any admin-session filtering. Lets us tell "packet arrived but
        // we're not admin'd" apart from "packet never arrived".
        printf("Meck: onCommandDataRecv from %s ts=%u text=\"%.40s%s\" "
               "(admin_idx=%d cli_pending=%d)\n",
               from.name, (unsigned)sender_timestamp,
               text ? text : "",
               (text && strlen(text) > 40) ? "..." : "",
               _admin_contact_idx, _cli_response_pending ? 1 : 0);

        // ---- Companion (app) CLI reply ----
        //
        // Push every CLI text reply to the companion app via the offline
        // queue, tagged TXT_TYPE_CLI_DATA. The app matches replies to
        // whichever CLI command it sent (it doesn't share state with the
        // device admin screen), and silently ignores unmatched ones. This
        // mirrors upstream MyMesh::onCommandDataRecv() which queues every
        // CLI reply regardless of who initiated it. We run this BEFORE
        // the device-side discard logic so the app gets its reply even
        // when no device admin session is active.
        meck_companion_push_cli_reply(from.id.pub_key, /*path_len*/ 0,
                                       sender_timestamp, /*snr_x4*/ 0, text);

        if (_admin_contact_idx < 0) {
            // No active admin session — discard. Could be a stale reply
            // from a session we tore down, or a CLI reply from a
            // contact other than the one we're admin'd on.
            return;
        }
        if (!_cli_response_pending) {
            // No outstanding CLI request — also discard.
            return;
        }

        // Sender match: compare the first 4 bytes of pub_key against
        // the live admin contact's pub_key. If the admin contact has
        // changed under us (shouldn't happen given single-session
        // policy, but defensive) the comparison fails and we drop.
        ContactInfo admin_contact;
        if (!getContactByIdx((uint32_t)_admin_contact_idx, admin_contact)) {
            return;
        }
        if (memcmp(from.id.pub_key, admin_contact.id.pub_key, 4) != 0) {
            return;
        }

        // Clear the pending flag — this consumes the in-flight CLI
        // request. Subsequent CLI replies from this contact without
        // an intervening uiSendCliCommand will be dropped, which is
        // correct (we have no way to know what they're a reply to).
        _cli_response_pending = false;

        xSemaphoreTake(_mutex, portMAX_DELAY);
        PendingAdminCli& slot = _pending_admin_cli[_pending_admin_cli_head];
        slot.valid = true;
        slot.contact_idx = _admin_contact_idx;
        strncpy(slot.text, text ? text : "", sizeof(slot.text) - 1);
        slot.text[sizeof(slot.text) - 1] = '\0';
        _pending_admin_cli_head = (_pending_admin_cli_head + 1) % P4_PENDING_ADMIN_RING;
        if (_pending_admin_cli_count < P4_PENDING_ADMIN_RING) {
            _pending_admin_cli_count++;
        } else {
            // Ring full — head wrapped past tail. Drop oldest unread by
            // advancing tail. Two-deep ring shouldn't ever hit this
            // unless the LVGL task is fully stalled, but the policy is
            // consistent with the DM ring.
            _pending_admin_cli_tail = (_pending_admin_cli_tail + 1) % P4_PENDING_ADMIN_RING;
            printf("Meck: pending admin CLI ring full, dropping oldest\n");
        }
        xSemaphoreGive(_mutex);

        printf("Meck: CLI response from %s: %.80s%s\n",
               from.name, text ? text : "",
               text && strlen(text) > 80 ? "..." : "");
    }

    void onSignedMessageRecv(const ContactInfo& from, mesh::Packet* pkt,
                              uint32_t sender_timestamp,
                              const uint8_t* sender_prefix, const char* text) override {
        // Room post receive path. BaseChatMesh auto-updates from.sync_since
        // and auto-ACKs (see BaseChatMesh.cpp onPeerDataRecv TXT_TYPE_SIGNED_PLAIN).
        // We stash the post into the pending ring; the LVGL task drains
        // via drainPendingPost(), demultiplexes by from.id.pub_key into a
        // per-room ring, persists to /sdcard/meshcore/posts.bin, and
        // re-renders if the room view is currently open.
        //
        // path_len convention matches the DM ring: 0xFF for direct route,
        // raw hop count for flooded.
        uint8_t path_len = 0xFF;
        float   snr      = 0.0f;
        if (pkt) {
            path_len = pkt->isRouteFlood() ? pkt->path_len : 0xFF;
            snr      = pkt->getSNR();
        }

        printf("Meck: signed msg from %s (ts=%u path=%u snr=%.1f sender_prefix=%02X%02X%02X%02X): %s\n",
               from.name, (unsigned)sender_timestamp,
               (unsigned)path_len, (double)snr,
               sender_prefix[0], sender_prefix[1], sender_prefix[2], sender_prefix[3],
               text);

        xSemaphoreTake(_mutex, portMAX_DELAY);
        PendingPostRecv& slot = _pending_post_recv[_pending_post_head];
        slot.valid = true;
        slot.sender_timestamp = sender_timestamp;
        slot.recv_millis = millis();
        slot.path_len = path_len;
        slot.snr_x4 = (int8_t)(snr * 4.0f);
        memcpy(slot.room_pub_key, from.id.pub_key, PUB_KEY_SIZE);
        strncpy(slot.room_name, from.name, sizeof(slot.room_name) - 1);
        slot.room_name[sizeof(slot.room_name) - 1] = '\0';
        memcpy(slot.sender_prefix, sender_prefix, 4);
        strncpy(slot.text, text, sizeof(slot.text) - 1);
        slot.text[sizeof(slot.text) - 1] = '\0';

        _pending_post_head = (_pending_post_head + 1) % P4_PENDING_POST_RING;
        if (_pending_post_count < P4_PENDING_POST_RING) {
            _pending_post_count++;
        } else {
            _pending_post_tail = (_pending_post_tail + 1) % P4_PENDING_POST_RING;
            printf("Meck: pending post ring full, dropping oldest unread\n");
        }
        xSemaphoreGive(_mutex);

        // Push to companion app
        int8_t snr4 = (int8_t)(snr * 4.0f);
        meck_companion_push_contact_msg(from.id.pub_key, path_len, 4 /*TXT_TYPE_SIGNED_PLAIN*/,
                                         sender_timestamp, snr4, sender_prefix, 4, text);
    }

    uint32_t calcFloodTimeoutMillisFor(uint32_t pkt_airtime_millis) const override {
        return 10000 + (6 * pkt_airtime_millis);
    }

    uint32_t calcDirectTimeoutMillisFor(uint32_t pkt_airtime_millis, uint8_t path_len) const override {
        uint8_t hops = path_len & 63;
        return 10000 + ((pkt_airtime_millis * 4 + 1000) * (hops + 1));
    }

    // ---- Radio tuning from saved settings (companion CLI, MeshCore v1.18) ----
    // The same overrides upstream's companion (and Meck Watch) use, reading
    // the values the Companion CLI and the app's Command Line set. Defaults
    // keep P4's behaviour from before these existed: airtime factor 1.0 (the
    // Dispatcher's old fixed value), RX delay base 10 (the Dispatcher's old
    // pow(10, ...)), interference check and AGC reset off.
    float getAirtimeBudgetFactor() const override {
        return _prefs ? _prefs->airtime_factor : 1.0f;
    }

    int calcRxDelay(float score, uint32_t air_time) const override {
        float base = _prefs ? _prefs->rx_delay_base : 10.0f;
        if (base <= 0.0f) return 0;
        return (int)((pow(base, 0.85f - score) - 1.0) * air_time);
    }

    // Forwarding delays (client repeat mode). Upstream's companion formulas.
    uint32_t getRetransmitDelay(const mesh::Packet* packet) override {
        float f = _prefs ? _prefs->tx_delay_factor : 0.5f;
        uint32_t t = (uint32_t)(_radio->getEstAirtimeFor(packet->getPathByteLen() + packet->payload_len + 2) * f);
        return getRNG()->nextInt(0, 5*t + 1);
    }
    uint32_t getDirectRetransmitDelay(const mesh::Packet* packet) override {
        float f = _prefs ? _prefs->direct_tx_delay_factor : 0.2f;
        uint32_t t = (uint32_t)(_radio->getEstAirtimeFor(packet->getPathByteLen() + packet->payload_len + 2) * f);
        return getRNG()->nextInt(0, 5*t + 1);
    }

    uint8_t getExtraAckTransmitCount() const override {
        return _prefs ? _prefs->multi_acks : 0;
    }

    int getInterferenceThreshold() const override {
        return _prefs ? _prefs->interference_threshold : 0;
    }

    int getAGCResetInterval() const override {
        return _prefs ? ((int)_prefs->agc_reset_interval) * 4000 : 0;   // stored as seconds / 4
    }

    // cad (MeshCore companion CLI, Settings > Experimental Features): the
    // Dispatcher passes this to the radio every noise-floor calibration tick
    // (2 s), as upstream. Only the LR2021 backend acts on it.
    bool getCADEnabled() const override {
        return _prefs ? _prefs->cad_enabled != 0 : false;
    }

#if MECK_BLE_GARMIN
    // Fires for every received flood packet, before the duplicate filter.
    // Counts repeats of our recent channel sends for the Garmin watch's
    // "Heard by" (ported from Meck's MyMesh::filterRecvFloodPacket).
    bool filterRecvFloodPacket(mesh::Packet* packet) override {
        if (packet->payload_len >= P4_SENT_FINGERPRINT_SIZE) {
            unsigned long now = millis();
            for (int i = 0; i < P4_SENT_TRACK_SIZE; i++) {
                P4SentTrack* t = &_sent_track[i];
                if (!t->active) continue;

                // Expire old entries
                if ((now - t->sent_millis) > P4_SENT_TRACK_EXPIRY_MS) {
                    t->active = false;
                    continue;
                }

                if (memcmp(packet->payload, t->fingerprint, P4_SENT_FINGERPRINT_SIZE) == 0) {
                    t->repeat_count++;
                    // Record only the FIRST hop of each echo -- the repeater
                    // that heard our transmission directly. Dedup so each
                    // direct repeater is listed once.
                    uint8_t hops = packet->path_len & 63;
                    uint8_t bph  = (packet->path_len >> 6) + 1;
                    if (hops > 0 && bph >= 1 && bph <= 2) {
                        bool seen = false;
                        for (int e = 0; e < t->echo_count; e++) {
                            if (memcmp(&t->echo_hash[e * bph], packet->path, bph) == 0) { seen = true; break; }
                        }
                        if (!seen && t->echo_count < P4_SENT_ECHO_MAX) {
                            t->echo_bph = bph;
                            memcpy(&t->echo_hash[t->echo_count * bph], packet->path, bph);
                            t->echo_snr[t->echo_count] = packet->_snr;
                            t->echo_count++;
                        }
                    }
                    break;  // found match, no need to check other entries
                }
            }
        }
        return false;  // never filter -- let normal processing continue
    }
#endif

    // Client repeat mode (upstream MeshCore v9; the Meck Watch's version):
    // forward floods while the app has switched it on. Echoes of our own
    // channel sends are never forwarded (see P4MeshTables::isOurOutgoing).
    bool allowPacketForward(const mesh::Packet* packet) override {
        if (!_prefs || !_prefs->client_repeat) return false;
        return !meck_tables_is_our_outgoing(packet);
    }

    void onSendTimeout() override {
        printf("Meck: onSendTimeout\n");
    }

    uint8_t onContactRequest(const ContactInfo& contact, uint32_t sender_timestamp,
                              const uint8_t* data, uint8_t len, uint8_t* reply) override {
        // Voice note packet or status request from a contact (voice by flood).
        if (data && len >= 1 && data[0] == MECK_VOICE_REQ_TYPE && _voiceReqHandler) {
            memcpy(reply, &sender_timestamp, 4);   // reflect the tag, as other replies do
            uint8_t n = _voiceReqHandler(contact, data, len, &reply[4]);
            return n ? 4 + n : 0;
        }
        uint8_t req_type = (data && len > 0) ? data[0] : 0xFF;
        printf("Meck: onContactRequest from %s req_type=0x%02X len=%u (not handled)\n",
               contact.name, (unsigned)req_type, (unsigned)len);
        return 0;
    }

    // ---- onContactResponse ----
    //
    // Fires when a binary response packet arrives from a contact. The
    // first 4 bytes are the response tag (the request's sender_timestamp
    // echoed back by the responder); the remaining bytes are the
    // request-type-specific payload.
    //
    // We dispatch three response types here:
    //   - Login response: matched by contact pub_key prefix against
    //     _pending_login_pk. sendLogin doesn't return a tag we can use
    //     for matching, so this is the only correlation we have.
    //   - Status response: matched by tag against _pending_status_tag.
    //     Payload is RepeaterStats (56 bytes) at offset 4.
    //   - Telemetry response: matched by tag against _pending_telemetry_tag.
    //     Payload is a CayenneLPP buffer at offset 4, variable length.
    //
    // Anything that doesn't match falls through silently.
    void onContactResponse(const ContactInfo& contact,
                            const uint8_t* data, uint8_t len) override {
        // Diagnostic entry log — fires for every response we get, with the
        // first 4 bytes of the contact pub_key, the response length, and
        // whichever pending handles are currently armed. Lets us tell
        // "callback never fired" apart from "callback fired but
        // mismatched" in the field.
        uint32_t cpk = 0;
        if (len >= 0) memcpy(&cpk, contact.id.pub_key, 4);
        printf("Meck: onContactResponse from %s contact_pk=0x%08X len=%u "
               "pending(login=0x%08X status=0x%08X telem=0x%08X)\n",
               contact.name, (unsigned)cpk, (unsigned)len,
               (unsigned)_pending_login_pk,
               (unsigned)_pending_status_tag,
               (unsigned)_pending_telemetry_tag);

        if (!data || len < 4) return;

        uint32_t tag;
        memcpy(&tag, data, 4);

        // Voice report (what a contact received of a note we sent).
        if (len > 4 && data[4] == MECK_VOICE_REQ_TYPE && _voiceRespHandler &&
            _voiceRespHandler(contact, &data[4], len - 4)) {
            return;
        }

        // Set by any companion branch below that forwards this response to
        // the app, so the unmatched-response push at the end of this
        // function doesn't send it a second time.
        bool companion_handled = false;

        // ---- Companion (app) admin path ----
        //
        // These branches run before the device branches and deliberately
        // fall through (no `return`) so both sides can react to the same
        // response if both happen to be awaiting one. Each clears its own
        // pending state so a late retransmit can't re-dispatch.

        // Companion login response: matched by contact pub_key prefix
        // against _companion_pending_login_pk (sendLogin doesn't return a
        // tag we can use). Payload bytes mirror what the device branch
        // below reads: data[4]=status, data[5]=keep_alive*16, data[6]=is_admin,
        // data[7]=ACL permissions, data[8..11]=uniqueness blob, data[12]=fw_ver.
        if (_companion_pending_login_pk != 0 &&
            memcmp(&_companion_pending_login_pk, contact.id.pub_key, 4) == 0) {
            _companion_pending_login_pk = 0;

            bool success = (len >= 5 && data[4] == RESP_SERVER_LOGIN_OK);
            if (success) {
                uint16_t keep_alive_secs = (len >= 6) ? ((uint16_t)data[5]) * 16 : 0;
                uint8_t  is_admin        = (len >= 7) ? data[6]  : 0;
                uint8_t  acl_perms       = (len >= 8) ? data[7]  : 0;
                uint8_t  fw_ver_level    = (len >= 13) ? data[12] : 0;

                if (keep_alive_secs > 0) {
                    startConnection(contact, keep_alive_secs);
                }

                meck_companion_push_login_success(contact.id.pub_key, tag,
                                                  is_admin, acl_perms, fw_ver_level);
                printf("Meck: companion login OK from %s is_admin=%u acl=0x%02X fw=%u\n",
                       contact.name, (unsigned)is_admin,
                       (unsigned)acl_perms, (unsigned)fw_ver_level);
            } else {
                meck_companion_push_login_fail(contact.id.pub_key);
                printf("Meck: companion login FAIL from %s\n", contact.name);
            }
            companion_handled = true;
            // fall through to device branches below
        }

        // Companion status response: matched by tag against
        // _companion_pending_status_tag. Payload (after the 4-byte tag)
        // is forwarded verbatim to the app, which knows how to parse
        // RepeaterStats.
        if (_companion_pending_status_tag != 0 && tag == _companion_pending_status_tag) {
            _companion_pending_status_tag = 0;
            uint8_t payload_len = (len > 4) ? (uint8_t)(len - 4) : 0;
            meck_companion_push_status_response(contact.id.pub_key,
                                                payload_len > 0 ? &data[4] : nullptr,
                                                payload_len);
            printf("Meck: companion status response from %s (%u bytes)\n",
                   contact.name, (unsigned)payload_len);
            companion_handled = true;
            // fall through to device branches below
        }

        // Companion binary response: matched by tag against
        // _companion_pending_binary_tag. Used for GET_NEIGHBOURS, ACL
        // queries, and any other generic binary request the app sends
        // via CMD_SEND_BINARY_REQ. Payload (after the 4-byte tag) is
        // forwarded verbatim; the app parses it according to whatever
        // request type it sent.
        if (_companion_pending_binary_tag != 0 && tag == _companion_pending_binary_tag) {
            _companion_pending_binary_tag = 0;
            uint8_t payload_len = (len > 4) ? (uint8_t)(len - 4) : 0;
            meck_companion_push_binary_response(tag,
                                                payload_len > 0 ? &data[4] : nullptr,
                                                payload_len);
            printf("Meck: companion binary response from %s tag=0x%08X (%u bytes)\n",
                   contact.name, (unsigned)tag, (unsigned)payload_len);
            companion_handled = true;
            // fall through to device branches below
        }

        // Companion telemetry response (CMD_SEND_TELEMETRY_REQ, 39): matched
        // by tag against _companion_pending_telemetry_tag. The CayenneLPP
        // payload after the 4-byte tag is forwarded as it is.
        if (len > 4 && _companion_pending_telemetry_tag != 0 &&
            tag == _companion_pending_telemetry_tag) {
            _companion_pending_telemetry_tag = 0;
            meck_companion_push_telemetry_response(contact.id.pub_key, &data[4],
                                                   (uint8_t)(len - 4));
            printf("Meck: companion telemetry response from %s (%u bytes)\n",
                   contact.name, (unsigned)(len - 4));
            companion_handled = true;
            // fall through to device branches below
        }

        // ---- Login response ----
        // Matched by pub_key prefix. The 4-byte tag here is the
        // repeater's getCurrentTimeUnique() at the moment it processed
        // our login — the "Clock · At Login" value.
        if (_pending_login_pk != 0 &&
            memcmp(&_pending_login_pk, contact.id.pub_key, 4) == 0) {

            // Clear pending FIRST so any subsequent response (e.g. a
            // late retransmit) can't double-dispatch.
            _pending_login_pk = 0;

            bool success = false;
            uint8_t is_admin = 0;
            uint8_t permissions = 0;
            uint8_t fw_ver_level = 0;

            if (len >= 5 && data[4] == RESP_SERVER_LOGIN_OK) {
                success = true;
                // byte 5 is legacy keep-alive (ignored)
                if (len >= 7) is_admin = data[6];
                if (len >= 8) permissions = data[7];
                // bytes 8..11 are a random uniqueness blob (ignored)
                if (len >= 13) fw_ver_level = data[12];
            }

            // Cache session state in the Meck instance so
            // get-style queries (isAdminSessionActive,
            // getAdminContactIdx) report correct values immediately,
            // not after the LVGL drain completes. The pending ring
            // is just for the UI callback dispatch.
            if (success) {
                _admin_is_admin = (is_admin != 0);
                _admin_permissions = permissions;
                _admin_fw_ver_level = fw_ver_level;
                _admin_clock_at_login = tag;
            } else {
                // Login failed — tear down the session that
                // uiLoginToRepeater started. The contact_idx stays
                // valid in the pending entry so the UI can still
                // attribute the failure to the correct contact.
                _admin_contact_idx = -1;
            }

            xSemaphoreTake(_mutex, portMAX_DELAY);
            PendingAdminLogin& slot = _pending_admin_login[_pending_admin_login_head];
            slot.valid = true;
            slot.success = success;
            slot.is_admin = is_admin;
            slot.permissions = permissions;
            slot.fw_ver_level = fw_ver_level;
            slot.clock_tag = tag;
            // Contact index — the post-success _admin_contact_idx, or
            // the pre-clear value for failures. Look it up by pub_key
            // since we cleared on failure above.
            int cidx = -1;
            for (int i = 0; i < getNumContacts(); i++) {
                ContactInfo ci;
                if (getContactByIdx((uint32_t)i, ci) &&
                    memcmp(ci.id.pub_key, contact.id.pub_key, PUB_KEY_SIZE) == 0) {
                    cidx = i;
                    break;
                }
            }
            slot.contact_idx = cidx;
            _pending_admin_login_head = (_pending_admin_login_head + 1) % P4_PENDING_ADMIN_RING;
            if (_pending_admin_login_count < P4_PENDING_ADMIN_RING) {
                _pending_admin_login_count++;
            } else {
                _pending_admin_login_tail = (_pending_admin_login_tail + 1) % P4_PENDING_ADMIN_RING;
            }
            xSemaphoreGive(_mutex);

            printf("Meck: login response from %s: success=%d is_admin=%u perms=0x%02X fw_ver=%u\n",
                   contact.name, success ? 1 : 0,
                   (unsigned)is_admin, (unsigned)permissions, (unsigned)fw_ver_level);
            return;
        }

        // ---- Status response ----
        // Matched by tag. Payload is RepeaterStats (56 bytes) at
        // data[4..59]. Reject anything that doesn't match the
        // expected size — the wire format is fixed, so a mismatch
        // means either firmware skew on the repeater side or a
        // mid-flight protocol change we haven't caught up to.
        if (_pending_status_tag != 0 && tag == _pending_status_tag) {
            _pending_status_tag = 0;

            if (len < 4 + sizeof(RepeaterStats)) {
                printf("Meck: status response too short (got %u, need %u)\n",
                       (unsigned)len, (unsigned)(4 + sizeof(RepeaterStats)));
                return;
            }

            xSemaphoreTake(_mutex, portMAX_DELAY);
            PendingAdminStatus& slot = _pending_admin_status[_pending_admin_status_head];
            slot.valid = true;
            memcpy(&slot.stats, &data[4], sizeof(RepeaterStats));
            slot.clock_tag = tag;
            slot.contact_idx = _admin_contact_idx;
            _pending_admin_status_head = (_pending_admin_status_head + 1) % P4_PENDING_ADMIN_RING;
            if (_pending_admin_status_count < P4_PENDING_ADMIN_RING) {
                _pending_admin_status_count++;
            } else {
                _pending_admin_status_tail = (_pending_admin_status_tail + 1) % P4_PENDING_ADMIN_RING;
            }
            xSemaphoreGive(_mutex);

            printf("Meck: status response from %s: batt=%u uptime=%u qlen=%u\n",
                   contact.name,
                   (unsigned)slot.stats.batt_milli_volts,
                   (unsigned)slot.stats.total_up_time_secs,
                   (unsigned)slot.stats.curr_tx_queue_len);
            return;
        }

        // ---- Telemetry response ----
        // Matched by tag. Payload is CayenneLPP at data[4..len-1].
        // The buffer length isn't fixed — repeaters with few sensors
        // return short payloads, ones with many sensors longer. Cap
        // at our PendingAdminTelemetry.lpp buffer size.
        if (_pending_telemetry_tag != 0 && tag == _pending_telemetry_tag) {
            _pending_telemetry_tag = 0;

            uint8_t lpp_len = (len > 4) ? (uint8_t)(len - 4) : 0;
            if (lpp_len > sizeof(PendingAdminTelemetry::lpp)) {
                printf("Meck: telemetry response truncated (%u → %u)\n",
                       (unsigned)lpp_len, (unsigned)sizeof(PendingAdminTelemetry::lpp));
                lpp_len = sizeof(PendingAdminTelemetry::lpp);
            }

            xSemaphoreTake(_mutex, portMAX_DELAY);
            PendingAdminTelemetry& slot = _pending_admin_telemetry[_pending_admin_telemetry_head];
            slot.valid = true;
            slot.clock_tag = tag;
            slot.contact_idx = _admin_contact_idx;
            slot.lpp_len = lpp_len;
            if (lpp_len > 0) {
                memcpy(slot.lpp, &data[4], lpp_len);
            }
            _pending_admin_telemetry_head = (_pending_admin_telemetry_head + 1) % P4_PENDING_ADMIN_RING;
            if (_pending_admin_telemetry_count < P4_PENDING_ADMIN_RING) {
                _pending_admin_telemetry_count++;
            } else {
                _pending_admin_telemetry_tail = (_pending_admin_telemetry_tail + 1) % P4_PENDING_ADMIN_RING;
            }
            xSemaphoreGive(_mutex);

            printf("Meck: telemetry response from %s: %u LPP bytes\n",
                   contact.name, (unsigned)lpp_len);
            return;
        }

        // ---- Neighbours response (REQ_TYPE_GET_NEIGHBOURS) ----
        // Matched by tag. Wire layout after the 4-byte tag prefix:
        //   [4-5]  total_count   (uint16_t, total neighbours on repeater)
        //   [6-7]  results_count (uint16_t, entries in this page)
        //   [8..]  results_count entries, each of:
        //            prefix_len bytes pubkey prefix
        //            4 bytes heard_seconds_ago (uint32_t)
        //            1 byte snr*4 (int8_t)
        // prefix_len is whatever the request specified; the UI always
        // requests 4 bytes, so we expect entries of 9 bytes each.
        if (_pending_neighbours_tag != 0 && tag == _pending_neighbours_tag) {
            _pending_neighbours_tag = 0;

            if (len < 8) {
                printf("Meck: neighbours response too short (got %u, need >=8)\n",
                       (unsigned)len);
                return;
            }

            uint16_t total_count = 0, results_count = 0;
            memcpy(&total_count,   &data[4], 2);
            memcpy(&results_count, &data[6], 2);

            uint8_t prefix_len = _pending_neighbours_prefix_len;
            uint16_t requested_offset = _pending_neighbours_offset;
            int entry_size = prefix_len + 4 + 1;
            int entries_room = (len > 8) ? ((len - 8) / entry_size) : 0;

            if (results_count > entries_room) {
                printf("Meck: neighbours response truncated "
                       "(claimed=%u room=%d)\n",
                       (unsigned)results_count, entries_room);
                results_count = (uint16_t)entries_room;
            }
            if (results_count > MECK_NEIGHBOURS_MAX_PAGE) {
                printf("Meck: neighbours response over page cap (%u > %d)\n",
                       (unsigned)results_count, MECK_NEIGHBOURS_MAX_PAGE);
                results_count = MECK_NEIGHBOURS_MAX_PAGE;
            }

            xSemaphoreTake(_mutex, portMAX_DELAY);
            PendingAdminNeighbours& slot =
                _pending_admin_neighbours[_pending_admin_neighbours_head];
            slot.valid = true;
            slot.total_count = total_count;
            slot.page_count  = results_count;
            slot.offset      = requested_offset;
            slot.contact_idx = _admin_contact_idx;
            const uint8_t* p = &data[8];
            for (uint16_t i = 0; i < results_count; i++) {
                NeighbourEntry& e = slot.entries[i];
                // Copy up to 4 bytes of prefix, zero-pad if the request
                // asked for fewer (defensive: UI always requests 4).
                memset(e.prefix, 0, sizeof(e.prefix));
                uint8_t pcopy = (prefix_len < (uint8_t)sizeof(e.prefix))
                                ? prefix_len : (uint8_t)sizeof(e.prefix);
                memcpy(e.prefix, p, pcopy);
                p += prefix_len;
                memcpy(&e.secs_ago, p, 4);
                p += 4;
                e.snr_x4 = (int8_t)*p;
                p += 1;
            }
            _pending_admin_neighbours_head =
                (_pending_admin_neighbours_head + 1) % P4_PENDING_ADMIN_RING;
            if (_pending_admin_neighbours_count < P4_PENDING_ADMIN_RING) {
                _pending_admin_neighbours_count++;
            } else {
                _pending_admin_neighbours_tail =
                    (_pending_admin_neighbours_tail + 1) % P4_PENDING_ADMIN_RING;
            }
            xSemaphoreGive(_mutex);

            printf("Meck: neighbours response from %s: total=%u page=%u offset=%u\n",
                   contact.name,
                   (unsigned)total_count, (unsigned)results_count,
                   (unsigned)requested_offset);
            return;
        }

        // Unmatched response. Could be a late reply from a torn-down
        // session, a response type we don't handle yet (ACL list, owner
        // info), or telemetry a node pushes on its own. Unless a companion
        // branch above already forwarded it, pass it to the app as
        // PUSH_CODE_BINARY_RESPONSE, as upstream MeshCore does (PR #3497):
        // [0x8C][0 reserved][4-byte tag][payload].
        printf("Meck: unmatched contact response from %s, tag=0x%08X, len=%u\n",
               contact.name, (unsigned)tag, (unsigned)len);
        if (!companion_handled) {
            uint8_t payload_len = (len > 4) ? (uint8_t)(len - 4) : 0;
            meck_companion_push_binary_response(tag,
                                                payload_len > 0 ? &data[4] : nullptr,
                                                payload_len);
        }
    }

    // ---- Advert handling (update recent heard + clock sync) ----

    void onAdvertRecv(mesh::Packet* packet, const mesh::Identity& id,
                       uint32_t timestamp, const uint8_t* app_data, size_t app_data_len) override {
        BaseChatMesh::onAdvertRecv(packet, id, timestamp, app_data, app_data_len);

        // Sort-order override for the contacts list.
        //
        // BaseChatMesh::onAdvertRecv early-returns at its replay-attack
        // guard if the advert's sender-claimed timestamp isn't strictly
        // greater than the contact's stored last_advert_timestamp. That
        // path leaves both last_advert_timestamp AND lastmod unupdated.
        // The contacts list sorts by lastmod (= our local RTC time at
        // last contact activity), so without this override, any node
        // whose sender clock is stuck or behind would sit permanently at
        // the bottom of the list regardless of how recently we actually
        // heard from it.
        //
        // We unconditionally bump lastmod to local RTC time on any
        // pubkey-matching advert. In the non-replay case the base class
        // has already set lastmod to the same value at its line 175,
        // so this is a harmless no-op. In the replay case it's the only
        // update that runs.
        //
        // Safe to write contacts[] without _mutex here: contacts[] is
        // BaseChatMesh-owned and writes from this task happen alongside
        // the base class's own non-locked writes (lines 168-175). _mutex
        // in this class protects only _recent[] and _discovered[].
        ContactInfo* known = lookupContactByPubKey(id.pub_key, PUB_KEY_SIZE);
        if (known != NULL) {
            known->lastmod = _rtc_ref.getCurrentTime();
        }

        // Clock sync: first valid sync wins, then we trust our own clock.
        // Window is deliberately wide so we don't reject the entire mesh
        // because of a missed annual constant bump. Real-world clock drift
        // / mis-set time on a peer is the main thing this catches.
        //
        // 1730419200 = 1 Nov 2025 00:00 UTC  (floor)
        // 1956528000 = 1 Jan 2032 00:00 UTC  (ceiling — covers ~5 years of
        //   forward drift; bump again well before 2031).
        const uint32_t MIN_VALID = 1730419200U;
        const uint32_t MAX_VALID = 1956528000U;
        // Threshold: build epoch minus 7 days. Builds flashed within
        // a week of compilation are "already synced" and ignore peer
        // adverts. Older builds (e.g. a binary flashed weeks after
        // it was compiled) fall below threshold and accept the first
        // valid advert. Self-maintaining — no manual bumps needed.
        const uint32_t SYNC_THRESHOLD = P4RTCClock::compileTimeEpoch() - 7U * 86400U;
        uint32_t our_time = _rtc_ref.getCurrentTime();
        bool synced = our_time >= SYNC_THRESHOLD;
        if (timestamp < MIN_VALID || timestamp >= MAX_VALID) {
            // Rogue, stale, or peer-clock-misconfigured advert. Print every
            // time so peer clock issues are visible — this sometimes catches
            // a phone whose date is set wrong, or a companion firmware bug
            // computing the wrong epoch. Include both sides for diagnosis.
            int32_t skew = (int32_t)((int64_t)timestamp - (int64_t)our_time);
            printf("Meck: advert ts out of range — advert=%lu our=%lu "
                   "skew=%+ld s, valid=%lu..%lu\n",
                   (unsigned long)timestamp, (unsigned long)our_time,
                   (long)skew,
                   (unsigned long)MIN_VALID, (unsigned long)MAX_VALID);
        } else if (!synced) {
            _rtc_ref.setCurrentTime(timestamp);
            printf("Meck: clock synced to %lu (was %lu)\n",
                   (unsigned long)timestamp, (unsigned long)our_time);
        }
        // After first sync, ignore all further timestamps until reboot or a
        // higher-authority source (GPS, NTP) lands.

        // Extract name from advert data for UI
        char name[32] = "???";
        uint8_t adv_type = 0;
        if (app_data_len > 0) {
            AdvertDataParser parser(app_data, app_data_len);
            const char* n = parser.getName();
            if (n && n[0]) {
                strncpy(name, n, sizeof(name) - 1);
                name[sizeof(name) - 1] = '\0';
            }
            adv_type = parser.getType();
        }

        float rssi = packet->getSNR() > -100 ? _radio->getLastRSSI() : 0;
        float snr = _radio->getLastSNR();
        uint8_t path_len = packet->isRouteFlood() ? packet->path_len : 0xFF;

        printf("Meck: advert from '%s' [%02X%02X] RSSI=%.0f SNR=%.1f\n",
               name, id.pub_key[0], id.pub_key[1], rssi, snr);

        xSemaphoreTake(_mutex, portMAX_DELAY);

        // Dedup: invalidate any existing entry for this node so it
        // moves to the newest slot with fresh RSSI/SNR/timestamp
        for (int i = 0; i < P4_RECENT_HEARD_SIZE; i++) {
            if (_recent[i].valid &&
                memcmp(_recent[i].pub_key_prefix, id.pub_key, 4) == 0) {
                _recent[i].valid = false;
                break;
            }
        }

        _recent_newest = (_recent_newest + 1) % P4_RECENT_HEARD_SIZE;
        P4RecentHeard& r = _recent[_recent_newest];
        strncpy(r.name, name, sizeof(r.name) - 1);
        r.name[sizeof(r.name) - 1] = '\0';
        memcpy(r.pub_key_prefix, id.pub_key, 4);
        memcpy(r.pub_key, id.pub_key, sizeof(r.pub_key));
        r.rssi = rssi;
        r.snr = snr;
        r.path_len = path_len;
        r.timestamp = timestamp;
        r.adv_type = adv_type;
        r.valid = true;
        if (_recent_count < P4_RECENT_HEARD_SIZE) _recent_count++;
        _recent_dirty = true;

        // Cache inbound path for CMD_GET_ADVERT_PATH (42).
        // The companion app uses this to display route details.
        if (packet->isRouteFlood() && mesh::Packet::isValidPathLen(packet->path_len)) {
            P4AdvertPath* slot = &_advert_paths[0];
            uint32_t oldest = 0xFFFFFFFF;
            for (int j = 0; j < P4_ADVERT_PATH_TABLE_SIZE; j++) {
                if (memcmp(_advert_paths[j].pubkey_prefix, id.pub_key,
                           sizeof(slot->pubkey_prefix)) == 0) {
                    slot = &_advert_paths[j];
                    break;
                }
                if (_advert_paths[j].recv_timestamp < oldest) {
                    oldest = _advert_paths[j].recv_timestamp;
                    slot = &_advert_paths[j];
                }
            }
            memcpy(slot->pubkey_prefix, id.pub_key, sizeof(slot->pubkey_prefix));
            strncpy(slot->name, name, sizeof(slot->name) - 1);
            slot->name[sizeof(slot->name) - 1] = '\0';
            slot->recv_timestamp = _rtc_ref.getCurrentTime();
            slot->path_len = mesh::Packet::copyPath(slot->path, packet->path, packet->path_len);
        }

        // Discovery list is strictly tag-validated DISCOVER_RESP entries
        // (see onControlDataRecv). Passive adverts heard during the scan
        // window are not listed.
        xSemaphoreGive(_mutex);
    }

    // ---- Other overrides ----

    void onDiscoveredContact(ContactInfo& contact, bool is_new,
                              uint8_t path_len, const uint8_t* path) override {
#if CONFIG_MECK_LORAFISH
        // The pet grows on adverts heard while no app is connected (as
        // LoRagotchi-DX's UITask::onDiscoveredContact).
        if (!meck_lorafish_app_connected()) loRaFishOnContactAdvert();
#endif
        // Tell a connected app about the advert, as Meck: the full contact
        // for a new node (PUSH_CODE_NEW_ADVERT), else just the key
        // (PUSH_CODE_ADVERT) so the app refreshes that contact.
        if (is_new) {
            meck_companion_push_new_advert(&contact);
        } else {
            meck_companion_push_advert(contact.id.pub_key);
        }
        if (is_new) {
            printf("Meck: new contact '%s' [%02X%02X] hops=%d\n",
                   contact.name, contact.id.pub_key[0], contact.id.pub_key[1], path_len);
            // Only persist when the node is actually in contacts[]. The base
            // class also fires this with is_new=true on its no-add paths
            // (auto-add disabled for the type, or contacts[] full), passing a
            // stack copy that was never added to our list. Scheduling a save
            // there re-persists the unchanged set on every advert from a
            // non-contact node.
            if (lookupContactByPubKey(contact.id.pub_key, PUB_KEY_SIZE) != NULL) {
                scheduleLazyContactSave();
            }
        }
    }

    void onContactPathUpdated(const ContactInfo& contact) override {
        printf("Meck: onContactPathUpdated for %s, new out_path_len=%u\n",
               contact.name,
               contact.out_path_len == OUT_PATH_UNKNOWN
                   ? 0 : (contact.out_path_len & 0x3F));
        // Tell a connected app the contact's path changed (PUSH_CODE_PATH_UPDATED), as Meck
        meck_companion_push_path_updated(contact.id.pub_key);
    }

    // NOTE: do NOT override onContactPathRecv here. The base class
    // implementation in BaseChatMesh updates the contact's out_path,
    // fires onContactPathUpdated, processes any piggybacked ACK, and
    // dispatches any piggybacked PAYLOAD_TYPE_RESPONSE via
    // onContactResponse. An earlier no-op override silently swallowed
    // every path-update packet — DMs and channel messages were
    // unaffected (different code paths), but flood-then-direct path
    // optimisation and ALL anon-request responses (login, region list,
    // owner info, clock query) were broken because the response is
    // delivered as an "extra" payload inside the path-return packet.
    //
    // The override below handles only the app's path discovery reply
    // (CMD_SEND_PATH_DISCOVERY_REQ, 52), as Meck does, and passes everything
    // else to the base class.
    bool onContactPathRecv(ContactInfo& contact, uint8_t* in_path, uint8_t in_path_len,
                           uint8_t* out_path, uint8_t out_path_len, uint8_t extra_type,
                           uint8_t* extra, uint8_t extra_len) override {
        if (extra_type == PAYLOAD_TYPE_RESPONSE && extra_len > 4) {
            uint32_t tag;
            memcpy(&tag, extra, 4);
            if (_companion_pending_discovery_tag != 0 && tag == _companion_pending_discovery_tag) {
                _companion_pending_discovery_tag = 0;
                if (mesh::Packet::isValidPathLen(in_path_len) &&
                    mesh::Packet::isValidPathLen(out_path_len)) {
                    meck_companion_push_path_discovery(contact.id.pub_key, out_path, out_path_len,
                                                       in_path, in_path_len);
                } else {
                    printf("Meck: onContactPathRecv, invalid path sizes: %u, %u\n",
                           (unsigned)in_path_len, (unsigned)out_path_len);
                }
                return false;  // DON'T send reciprocal path!
            }
        }
        return BaseChatMesh::onContactPathRecv(contact, in_path, in_path_len, out_path,
                                               out_path_len, extra_type, extra, extra_len);
    }

    // PAYLOAD_TYPE_CONTROL (0x0B) handler. The base Mesh class delivers
    // control packets here for application-level processing. We use it
    // to catch DISCOVER_RESP replies to the DISCOVER_REQ we sent at
    // startDiscovery(). Wire format per docs/payloads.md:
    //
    //   DISCOVER_RESP:
    //     [0]: flags  — upper nibble 0x9 (subtype), lower nibble = node_type
    //                   (1=chat, 2=repeater, 3=room, 4=sensor)
    //     [1]: snr    — SNR × 4, signed byte (responder's measured SNR
    //                   when receiving our DISCOVER_REQ)
    //     [2..5]: tag (uint32 LE) — echoes our request tag
    //     [6..]: pubkey — 8 bytes if our REQ had prefix_only=1, else 32
    //
    // We sent prefix_only=0, so we expect 32-byte pubkeys. We also
    // filtered our REQ to type_filter=0x02 (repeaters only), so any
    // well-behaved responder will be a repeater — we still sanity-check
    // node_type==2 in case of a stale REQ ID collision.
    //
    // Note: name isn't carried in DISCOVER_RESP — the protocol only
    // returns identity (pubkey) and signal info. If the responder is
    // already a contact we use that name; otherwise we display the
    // pubkey prefix and the user can tap Add to fetch a full identity
    // later via the normal advert path.
    void onControlDataRecv(mesh::Packet* pkt) override {
        BaseChatMesh::onControlDataRecv(pkt);

        if (!pkt) return;

        // Every control packet also goes to the app (PUSH_CODE_CONTROL_DATA),
        // as upstream's companion does: the app's Discover nodes (command 55)
        // reads the DISCOVER_RESP replies. Dropped if the app isn't connected.
        meck_companion_push_control_data((int8_t)(_radio->getLastSNR() * 4),
                                         (int8_t)_radio->getLastRSSI(),
                                         pkt->path_len, pkt->payload, pkt->payload_len);
#if CONFIG_MECK_LORAFISH
        loRaFishOnControlData(pkt->payload, pkt->payload_len);   // LoRaGotchi Range Check
#endif

        // UNCONDITIONAL DIAGNOSTIC: log every control packet that arrives,
        // before any subtype/tag/active filtering, so we can verify:
        //   1. that the radio is hearing CONTROL packets at all on the
        //      currently-configured channel
        //   2. that our onControlDataRecv override is being called
        //   3. the actual on-wire byte layout (any responder firmware
        //      version skew, tag byte-order issues, etc., become visible)
        //
        // Once discovery is observed working, this block should be
        // removed or gated behind a verbose-logging flag.
        {
            uint8_t flags = (pkt->payload_len > 0) ? pkt->payload[0] : 0;
            uint8_t subtype = (flags >> 4) & 0x0F;
            printf("Meck: onControlDataRecv pl_len=%u subtype=0x%X "
                   "route=%s path_len=%u snr=%.1fdB raw=",
                   (unsigned)pkt->payload_len, (unsigned)subtype,
                   pkt->isRouteFlood() ? "flood" : "direct",
                   (unsigned)pkt->path_len, pkt->getSNR());
            int dump = pkt->payload_len < 32 ? pkt->payload_len : 32;
            for (int i = 0; i < dump; i++) printf("%02X", pkt->payload[i]);
            printf("\n");
        }

        if (pkt->payload_len < 6) return;
        uint8_t flags = pkt->payload[0];
        uint8_t subtype = (flags >> 4) & 0x0F;
        if (subtype != 0x9) return;  // not DISCOVER_RESP

        uint8_t node_type = flags & 0x0F;
        int8_t  snr_x4    = (int8_t)pkt->payload[1];
        uint32_t rsp_tag = 0;
        memcpy(&rsp_tag, &pkt->payload[2], 4);

        if (!_discovery_active) {
            printf("Meck: DISCOVER_RESP arrived but discovery not active\n");
            return;
        }
        if (rsp_tag != _discovery_tag) {
            printf("Meck: DISCOVER_RESP tag mismatch — got %08X expected %08X\n",
                   (unsigned)rsp_tag, (unsigned)_discovery_tag);
            return;
        }
        if (node_type != 2 /* repeater */ && node_type != 3 /* room */) {
            printf("Meck: DISCOVER_RESP node_type=%u (not repeater/room), skipping\n",
                   (unsigned)node_type);
            return;
        }

        // pubkey starts at offset 6; remaining bytes determine 8 vs 32.
        uint16_t pk_len = pkt->payload_len - 6;
        if (pk_len < 8) return;
        uint8_t pubkey[32];
        memset(pubkey, 0, sizeof(pubkey));
        memcpy(pubkey, &pkt->payload[6], pk_len < 32 ? pk_len : 32);

        // Look up name from existing contacts (DISCOVER_RESP doesn't
        // carry it). If unknown, render a short pubkey prefix as the
        // name placeholder.
        char name[32] = "";
        int n = getNumContacts();
        for (int i = 0; i < n; i++) {
            ContactInfo ci;
            if (!getContactByIdx(i, ci)) continue;
            if (memcmp(ci.id.pub_key, pubkey, pk_len < 32 ? pk_len : 32) == 0) {
                strncpy(name, ci.name, sizeof(name) - 1);
                name[sizeof(name) - 1] = '\0';
                break;
            }
        }
        if (!name[0]) {
            const char* type_prefix = (node_type == 3) ? "Room" : "Rptr";
            snprintf(name, sizeof(name), "%s %02X%02X%02X%02X",
                     type_prefix,
                     pubkey[0], pubkey[1], pubkey[2], pubkey[3]);
        }

        printf("Meck: DISCOVER_RESP from %02X%02X%02X%02X type=%u "
               "snr=%.1fdB tag=%08X (name='%s')\n",
               pubkey[0], pubkey[1], pubkey[2], pubkey[3],
               (unsigned)node_type, snr_x4 / 4.0f,
               (unsigned)rsp_tag, name);

        xSemaphoreTake(_mutex, portMAX_DELAY);

        // Dedup by pubkey prefix (4 bytes is enough; we accept 8 or 32
        // byte responses but prefixes are unique within radio range).
        int slot = -1;
        for (int i = 0; i < _discovered_count; i++) {
            if (_discovered[i].valid &&
                memcmp(_discovered[i].pub_key, pubkey, 4) == 0) {
                slot = i;
                break;
            }
        }
        if (slot < 0) {
            if (_discovered_count < P4_DISCOVERED_SIZE) {
                slot = _discovered_count++;
            } else {
                // Full — evict cached entry if any, else oldest live.
                slot = 0;
                for (int i = 0; i < P4_DISCOVERED_SIZE; i++) {
                    if (_discovered[i].heard_ms == 0) { slot = i; break; }
                }
                if (_discovered[slot].heard_ms != 0) {
                    unsigned long oldest = _discovered[0].heard_ms;
                    for (int i = 1; i < P4_DISCOVERED_SIZE; i++) {
                        if (_discovered[i].heard_ms < oldest) {
                            slot = i;
                            oldest = _discovered[i].heard_ms;
                        }
                    }
                }
            }
        }

        DiscoveredNode& d = _discovered[slot];
        d.valid = true;
        strncpy(d.name, name, sizeof(d.name) - 1);
        d.name[sizeof(d.name) - 1] = '\0';
        memcpy(d.pub_key, pubkey, 32);
        d.adv_type  = node_type;
        // Sentinel: 0 means "cached, no live read". If a live read
        // happens to be exactly 0 SNR (rare), nudge by 1 so the UI
        // still treats it as live data.
        d.snr_x4    = (snr_x4 == 0) ? 1 : snr_x4;
        d.path_len  = 0;  // zero-hop response by definition
        d.heard_ms  = millis();
        d.already_in_contacts = hasContactWithPubKey(pubkey);
        _discovery_dirty = true;
        xSemaphoreGive(_mutex);
    }

    // ---- Auto-add config (reads from prefs) ----

    bool isAutoAddEnabled() const override {
        return _prefs ? (_prefs->manual_add_contacts == 0) : true;
    }

    bool shouldAutoAddContactType(uint8_t type) const override {
        if (!_prefs) return true;
        uint8_t cfg = _prefs->autoadd_config;
        // Manual Only is the manual bit with no per-type bits. The UI's
        // Custom mode sets the manual bit as well but keeps the wanted types
        // in the bits (settings_contacts_apply_mode / _get_mode in
        // MeckUI.cpp), so whenever any type bit is set the bits decide.
        if (_prefs->manual_add_contacts != 0 && (cfg & 0x1E) == 0) return false;
        // Check per-type bits in autoadd_config
        switch (type) {
            case 1: return (cfg & 0x02) != 0;  // ADV_TYPE_CHAT
            case 2: return (cfg & 0x04) != 0;  // ADV_TYPE_REPEATER
            case 3: return (cfg & 0x08) != 0;  // ADV_TYPE_ROOM
            case 4: return (cfg & 0x10) != 0;  // ADV_TYPE_SENSOR
            default: return true;
        }
    }

    bool shouldOverwriteWhenFull() const override {
        return _prefs ? ((_prefs->autoadd_config & 0x01) != 0) : true;
    }

    // Tell the app (PUSH_CODE_CONTACTS_FULL / PUSH_CODE_CONTACT_DELETED), as Meck
    void onContactsFull() override { meck_companion_push_contacts_full(); }
    void onContactOverwrite(const uint8_t* pub_key) override {
        meck_companion_push_contact_deleted(pub_key);
    }

    // Channel datagram received: passed to the app as
    // RESP_CODE_CHANNEL_DATA_RECV (as Meck).
    void onChannelDataRecv(const mesh::GroupChannel& channel, mesh::Packet* pkt,
                           uint16_t data_type, const uint8_t* data, size_t data_len) override {
        // Voice messages on the voice channel go to the P4's voice inbox,
        // and are also passed to the app below.
        if (data_type == MECK_VOICE_DATA_TYPE && _voiceChanHandler && data_len <= 255) {
            int vidx = findVoiceChannel();
            if (vidx >= 0 && findChannelIdx(channel) == vidx) {
                _voiceChanHandler(data, (uint8_t)data_len);
            }
        }
        meck_companion_push_channel_data((int8_t)(pkt->getSNR() * 4), findChannelIdx(channel),
                                         pkt->isRouteFlood() ? (uint8_t)pkt->path_len : 0xFF,
                                         data_type, data, (int)data_len);
    }
    uint8_t getAutoAddMaxHops() const override { return 4; }

    // Match an incoming ACK against the expected-ACK table populated by
    // sendDirectMessage. On a hit, flip `acked=true` on the table entry
    // (the UI polls this via lookupDMAckStatus to render "Delivered" on
    // the matching outgoing bubble) and return the contact pointer so
    // the base class can mark the contact's path as known-good.
    //
    // The `data` pointer is a 4-byte ack_crc as passed by
    // BaseChatMesh::onAckRecv — compared raw against the stored
    // expected_ack uint32_t (same layout, little-endian on RISC-V).
    //
    // Dedup: a duplicate ACK (re-broadcast by another repeater) is
    // suppressed by the acked flag — entries already marked acked are
    // skipped on subsequent passes. We deliberately keep expected_ack
    // populated rather than zeroing it, so lookupDMAckStatus can still
    // find the entry and report acked=true to the UI until the entry
    // rolls out of the circular table.
    //
    // Falls through to checkConnectionsAck if no DM table entry matched
    // — that path handles room-server connection ACKs (not used yet on
    // Meck-P4 but harmless to call and matches upstream).
    ContactInfo* processAck(const uint8_t* data) override {
#if CONFIG_MECK_LORAFISH
        {
            // LoRaGotchi DX: transport ACKs for the ARRIVED and RETURN
            // messages this node sends for a visiting fish.
            uint32_t guestHash; memcpy(&guestHash, data, 4);
            lorafish_lock();
            const bool arrival = acknowledgeLoRaFishArrival(guestHash);
            const bool guestReturn = !arrival && acknowledgeLoRaFishGuestReturn(guestHash);
            lorafish_unlock();
            if (arrival || guestReturn) {
                // Let BaseChatMesh consume the ACK and maintain the recipient's route.
                return lookupContactByPubKey(loragotchiDXGuest.ownerKey, 32);
            }
        }
#endif
        for (int i = 0; i < EXPECTED_ACK_TABLE_SIZE; i++) {
            if (_expected_ack_table[i].expected_ack == 0) continue;
            if (_expected_ack_table[i].acked) continue;  // already processed
            if (memcmp(data, &_expected_ack_table[i].expected_ack, 4) == 0) {
                ContactInfo* c = _expected_ack_table[i].contact;
                unsigned long trip_ms = millis() - _expected_ack_table[i].msg_sent_millis;
                _expected_ack_table[i].acked = true;
                printf("Meck: DM ACK matched (idx=%d, %s, trip=%lums)\n",
                       i, c ? c->name : "?", trip_ms);
                // Push to companion app
                meck_companion_push_send_confirmed(data, (uint32_t)trip_ms);
#if CONFIG_MECK_LORAFISH
                loRaFishOnAck();   // the pet notices the delivered message
#endif
                return c;
            }
        }
        return checkConnectionsAck(data);
    }

    // UI accessor: did the DM with this expected_ack get delivered, and
    // if not, when was it sent and what's its timeout window? Returns
    // true if the expected_ack is still in the table (acked or not);
    // false if it's been rolled over by newer sends. Callers should
    // treat "rolled out of table" as "delivery unknown" — for the UI
    // that means leaving the bubble's last-known status in place
    // (whichever was rendered before the entry rolled out).
    //
    // Used by rebuild_dm_bubbles to render the status footer:
    //   acked=true                                  → "✓ Delivered"
    //   !acked && (now - sent_millis) < timeout     → "Sending..."
    //   !acked && (now - sent_millis) >= timeout    → "Failed"
public:
    bool lookupDMAckStatus(uint32_t expected_ack,
                           bool& out_acked,
                           unsigned long& out_msg_sent_millis,
                           uint32_t& out_est_timeout_ms) const {
        if (expected_ack == 0) return false;
        for (int i = 0; i < EXPECTED_ACK_TABLE_SIZE; i++) {
            const ExpectedAckEntry& e = _expected_ack_table[i];
            if (e.expected_ack == expected_ack) {
                out_acked            = e.acked;
                out_msg_sent_millis  = e.msg_sent_millis;
                out_est_timeout_ms   = e.est_timeout_ms;
                return true;
            }
        }
        return false;
    }

    // UI bridge: persist one DM record to /sdcard/meshcore/dms.bin.
    // The caller (MeckUI's meck_dm_recv_dispatch for incoming, the
    // on_send_clicked echo path for outgoing) builds the P4MsgFileRecord
    // with channel_idx=0xFF, dm_peer_hash = first 4 bytes of the peer's
    // pub_key, and flags populated per P4_DM_FLAG_*. Returns true on
    // success. The record layout is shared with the channel store
    // (P4MsgFileRecord), but the magic and version differ so the two
    // files can be told apart on disk.
    //
    // out_offset (optional): if non-null, receives the byte offset
    // within dms.bin at which the record was written. The UI stores
    // this on the in-memory DMMessage so a later acked-state change
    // can be rewritten in place via rewriteDMRecord without scanning
    // the file.
    bool saveDMRecord(const P4MsgFileRecord& rec, uint32_t* out_offset = nullptr) {
        if (!_store) return false;
        return _store->appendDMRecord(P4_DM_FILE_MAGIC,
                                      P4_DM_FILE_VERSION,
                                      sizeof(P4MsgFileRecord),
                                      &rec,
                                      out_offset);
    }

    // UI bridge: rewrite an existing DM record in place at a known
    // file offset. Used when an ACK arrives for an outgoing DM and
    // the in-RAM message transitions from acked=false to acked=true:
    // the UI rebuilds the P4MsgFileRecord with P4_DM_FLAG_ACKED set
    // and calls this to persist the change.
    bool rewriteDMRecord(uint32_t file_offset, const P4MsgFileRecord& rec) {
        if (!_store) return false;
        return _store->rewriteDMRecord(P4_DM_FILE_MAGIC,
                                       P4_DM_FILE_VERSION,
                                       file_offset,
                                       sizeof(P4MsgFileRecord),
                                       &rec);
    }

    // UI bridge: load up to max_records persisted DM records on boot.
    // The UI then walks each record and demultiplexes by dm_peer_hash
    // into the appropriate per-contact ring. Returns the count loaded.
    int loadDMRecords(P4MsgFileRecord* out, int max_records) {
        if (!_store) return 0;
        return _store->loadDMRecords(P4_DM_FILE_MAGIC,
                                     P4_DM_FILE_VERSION,
                                     sizeof(P4MsgFileRecord),
                                     out,
                                     max_records);
    }

    // UI bridge: persist a single received room post (Piece B). Same
    // shape as saveDMRecord. The dispatch in MeckUI populates room
    // pub_key prefix + sender prefix + text and calls this; the data
    // store appends to /sdcard/meshcore/posts.bin under P4_POST_FILE_MAGIC.
    bool savePostRecord(const P4PostFileRecord& rec, uint32_t* out_offset = nullptr) {
        if (!_store) return false;
        return _store->appendPostRecord(P4_POST_FILE_MAGIC,
                                        P4_POST_FILE_VERSION,
                                        sizeof(P4PostFileRecord),
                                        &rec,
                                        out_offset);
    }

    // UI bridge: load persisted room posts on boot. The UI demuxes by
    // room_pub_key_prefix into the per-room ring.
    int loadPostRecords(P4PostFileRecord* out, int max_records) {
        if (!_store) return 0;
        return _store->loadPostRecords(P4_POST_FILE_MAGIC,
                                       P4_POST_FILE_VERSION,
                                       sizeof(P4PostFileRecord),
                                       out,
                                       max_records);
    }

    // ---- Trace path API ----
    //
    // The Trace Path screen calls traceMarkSent() right after it queues
    // a trace via createTrace() + sendDirect(), passing the tag returned
    // by createTrace and the millis() at send time. onTraceRecv (override
    // in protected: section) captures the matching response, fills
    // _trace_result under the mutex, and sets _trace_dirty. The UI
    // polls consumeTraceResult() each refresh tick; on a true return,
    // out is filled with the snapshot and the dirty flag clears.
    //
    // path_byte_len in the snapshot is the raw byte length of path_hashes
    // (hop_count * bytes_per_hop). bytes_per_hop comes from the trace
    // flags byte (flags & 0x03) + 1 — same convention as the trace
    // packet path_sz field per Packet.h. snr_count equals hop_count.
    //
    // Max hops covered: 32 (covers 2-byte mode's max). UI displays up
    // to this and truncates if a (very unlikely) larger trace comes in.

    static constexpr int MECK_TRACE_MAX_HOPS = 32;

    struct MeckTraceResult {
        uint32_t tag;
        uint32_t auth_code;
        uint8_t  flags;
        uint8_t  hop_count;
        uint8_t  bytes_per_hop;
        uint8_t  path_hashes[MECK_TRACE_MAX_HOPS * 2]; // max 32 hops × 2 bytes
        int8_t   path_snrs[MECK_TRACE_MAX_HOPS];        // SNR*4 per hop
        int8_t   final_snr;                             // SNR*4 of response heard locally
        uint32_t duration_ms;
    };

    // Called by the Trace Path screen immediately after queueing the
    // trace via sendDirect(). sent_at_ms should be the millis() value
    // captured at the same moment. Stored under the mutex so the
    // onTraceRecv handler can match by tag without races.
    void traceMarkSent(uint32_t tag, uint32_t auth_code, unsigned long sent_at_ms) {
        if (_mutex) xSemaphoreTake(_mutex, portMAX_DELAY);
        _trace_pending_tag  = tag;
        _trace_pending_auth = auth_code;
        _trace_sent_at_ms   = sent_at_ms;
        _trace_dirty        = false;
        if (_mutex) xSemaphoreGive(_mutex);
    }

    // UI polls this every refresh tick. Returns true ONCE per result —
    // atomically reads the snapshot and clears the dirty flag.
    bool consumeTraceResult(MeckTraceResult& out) {
        bool got = false;
        if (_mutex) xSemaphoreTake(_mutex, portMAX_DELAY);
        if (_trace_dirty) {
            out = _trace_result;
            _trace_dirty = false;
            got = true;
        }
        if (_mutex) xSemaphoreGive(_mutex);
        return got;
    }

    // Cancel any pending trace match. Called by the UI when the user
    // backs out of the trace screen or starts a new trace.
    void traceClearPending() {
        if (_mutex) xSemaphoreTake(_mutex, portMAX_DELAY);
        _trace_pending_tag  = 0;
        _trace_pending_auth = 0;
        _trace_sent_at_ms   = 0;
        _trace_dirty        = false;
        if (_mutex) xSemaphoreGive(_mutex);
    }

    // ---- Zero-hop ping (single-hop trace to a repeater) ----
    //
    // Sends a TRACE packet with a single hop hash (the target's pub_key
    // prefix) via sendDirect. The target repeater appends its received
    // SNR and retransmits; we receive the completed trace in onTraceRecv
    // which matches against _ping_pending_tag (separate from the Trace
    // screen's _trace_pending_tag so both can coexist).
    //
    // Result fields:
    //   duration_ms  — round-trip time in milliseconds
    //   snr_there    — SNR×4 at the target (from path_snrs[0])
    //   snr_back     — SNR×4 as received by us (from packet->_snr)

    struct MeckPingResult {
        uint32_t duration_ms;
        int8_t   snr_there;       // SNR×4 at the repeater
        int8_t   snr_back;        // SNR×4 heard locally
        char     target_name[32]; // repeater name for display
    };

    // Count contacts (repeaters and room servers only) whose pub_key
    // prefix matches the given contact at the specified byte width.
    // Used by the UI to decide whether to show a duplicate prefix
    // warning before sending a 1-byte ping.
    int countMatchingPrefixes(int contact_idx, int prefix_bytes) {
        ContactInfo target;
        if (!getContactByIdx((uint32_t)contact_idx, target)) return 0;

        int count = 0;
        for (int i = 0; i < getNumContacts(); i++) {
            ContactInfo ci;
            if (!getContactByIdx((uint32_t)i, ci)) continue;
            if (ci.type != 2 /* ADV_TYPE_REPEATER */ &&
                ci.type != 3 /* ADV_TYPE_ROOM */)
                continue;
            if (memcmp(ci.id.pub_key, target.id.pub_key, prefix_bytes) == 0)
                count++;
        }
        return count;
    }

    // Send a zero-hop ping (single-hop trace) to the contact at
    // contact_idx. path_hash_size is 1 or 2 (bytes per hop hash).
    // Returns true if the trace was queued successfully.
    bool uiSendPing(int contact_idx, uint8_t path_hash_size) {
        if (contact_idx < 0) return false;
        if (path_hash_size < 1 || path_hash_size > 2) return false;

        ContactInfo contact;
        if (!getContactByIdx((uint32_t)contact_idx, contact)) {
            printf("Meck: uiSendPing idx %d not found\n", contact_idx);
            return false;
        }

        uint32_t tag = 0, auth = 0;
        mesh::RNG *rng = getRNG();
        if (rng) {
            rng->random((uint8_t*)&tag,  4);
            rng->random((uint8_t*)&auth, 4);
        }
        uint8_t flags = (path_hash_size == 2) ? 1 : 0;

        mesh::Packet *pkt = createTrace(tag, auth, flags);
        if (!pkt) {
            printf("Meck: uiSendPing packet pool empty\n");
            return false;
        }

        // Single hop: the target's pub_key prefix
        uint8_t hop_hash[2];
        memcpy(hop_hash, contact.id.pub_key, path_hash_size);

        unsigned long now = millis();
        if (_mutex) xSemaphoreTake(_mutex, portMAX_DELAY);
        _ping_pending_tag  = tag;
        _ping_pending_auth = auth;
        _ping_sent_at_ms   = now;
        _ping_dirty        = false;
        strncpy(_ping_target_name, contact.name,
                sizeof(_ping_target_name) - 1);
        _ping_target_name[sizeof(_ping_target_name) - 1] = '\0';
        if (_mutex) xSemaphoreGive(_mutex);

        sendDirect(pkt, hop_hash, path_hash_size);

        printf("Meck: uiSendPing to %s tag=0x%08X %d-byte mode\n",
               contact.name, (unsigned)tag, (int)path_hash_size);
        return true;
    }

    // UI polls this every refresh tick. Returns true ONCE per result.
    bool consumePingResult(MeckPingResult& out) {
        bool got = false;
        if (_mutex) xSemaphoreTake(_mutex, portMAX_DELAY);
        if (_ping_dirty) {
            out = _ping_result;
            _ping_dirty = false;
            got = true;
        }
        if (_mutex) xSemaphoreGive(_mutex);
        return got;
    }

    // Cancel any pending ping. Called when the user leaves the contact
    // detail screen or starts a new ping.
    void pingClearPending() {
        if (_mutex) xSemaphoreTake(_mutex, portMAX_DELAY);
        _ping_pending_tag  = 0;
        _ping_pending_auth = 0;
        _ping_sent_at_ms   = 0;
        _ping_dirty        = false;
        if (_mutex) xSemaphoreGive(_mutex);
    }

    // ---- Contact custom path setters ----
    //
    // Used by the Path Editor screen. encoded_path_len is the standard
    // ContactInfo.out_path_len byte: bits[7:6]=hash size mode (0=1-byte,
    // 1=2-byte, 2=3-byte per hop), bits[5:0]=hop count. path_bytes is
    // hop_count × bytes_per_hop raw bytes (matches the path field of
    // a Packet's path[] array). Returns true on success, false if idx
    // is out of range.
    //
    // KNOWN LIMITATION: the base class onContactPathRecv unconditionally
    // replaces out_path whenever a new path is heard for the contact,
    // so a manually-set path can be overwritten by future advertisements.
    // Path lock support is not currently implemented.
    bool setContactCustomPath(int contact_idx, const uint8_t* path_bytes,
                              uint8_t encoded_path_len) {
        ContactInfo c;
        if (!getContactByIdx((uint32_t)contact_idx, c)) return false;
        ContactInfo* live = lookupContactByPubKey(c.id.pub_key, PUB_KEY_SIZE);
        if (!live) return false;

        uint8_t hops      = encoded_path_len & 63;
        uint8_t hash_size = (encoded_path_len >> 6) + 1;
        uint8_t byte_len  = hops * hash_size;
        if (byte_len > MAX_PATH_SIZE) return false;

        if (_mutex) xSemaphoreTake(_mutex, portMAX_DELAY);
        live->out_path_len = encoded_path_len;
        if (byte_len > 0 && path_bytes) {
            memcpy(live->out_path, path_bytes, byte_len);
        }
        _contacts_save_pending = true;
        _contacts_save_at = millis();
        if (_mutex) xSemaphoreGive(_mutex);
        return true;
    }

    // Reset a contact's path to OUT_PATH_UNKNOWN so auto-discovery
    // (flood) takes over again.
    bool clearContactCustomPath(int contact_idx) {
        ContactInfo c;
        if (!getContactByIdx((uint32_t)contact_idx, c)) return false;
        ContactInfo* live = lookupContactByPubKey(c.id.pub_key, PUB_KEY_SIZE);
        if (!live) return false;

        if (_mutex) xSemaphoreTake(_mutex, portMAX_DELAY);
        live->out_path_len = OUT_PATH_UNKNOWN;
        _contacts_save_pending = true;
        _contacts_save_at = millis();
        if (_mutex) xSemaphoreGive(_mutex);
        return true;
    }

protected:
    uint8_t getPathHashSize() const override {
        // path_hash_mode is a 0-indexed mode per the MeshCore companion
        // protocol: mode 0 = 1 byte, mode 1 = 2 bytes, mode 2 = 3 bytes.
        // Default is mode 0 (= 1 byte), which is the safe interop choice
        // until firmware >= 1.14 reaches critical mass on the network.
        return (_prefs ? _prefs->path_hash_mode : 0) + 1;
    }

    // Capture trace responses. Matched against the tag stored by
    // traceMarkSent(); non-matching traces (e.g. someone else's that
    // we happened to be on the path of) are ignored. The result is
    // stashed in _trace_result + dirty flag for the UI to poll.
    //
    // For TRACE, path_len from the base layer is the raw byte length of the
    // hash list, and the hash size is carried in `flags` (path_sz = flags &
    // 0x03, used as a shift). final_snr is read off the packet (its _snr
    // field is SNR×4 as set by the dispatcher during RX).
    void onTraceRecv(mesh::Packet* packet, uint32_t tag, uint32_t auth_code,
                     uint8_t flags, const uint8_t* path_snrs,
                     const uint8_t* path_hashes, uint8_t path_len) override {
        // Every trace result goes to the app (PUSH_CODE_TRACE_DATA), as Meck;
        // the app matches its own by tag.
        meck_companion_push_trace_data(path_len, flags, tag, auth_code, path_hashes,
                                       path_snrs, packet ? packet->_snr : 0);

        if (_mutex) xSemaphoreTake(_mutex, portMAX_DELAY);

        if (_trace_pending_tag != 0 && tag == _trace_pending_tag) {
            // hash size comes from flags (path_sz shift), not path_len's top
            // bits; hop count is the raw byte length divided by bytes-per-hop.
            uint8_t hash_size = 1 << (flags & 0x03);
            if (hash_size > 2) hash_size = 2;  // Result struct holds up to 2 bytes/hop
            uint8_t hops = hash_size ? (path_len / hash_size) : 0;
            if (hops > MECK_TRACE_MAX_HOPS) hops = MECK_TRACE_MAX_HOPS;

            _trace_result.tag           = tag;
            _trace_result.auth_code     = auth_code;
            _trace_result.flags         = flags;
            _trace_result.hop_count     = hops;
            _trace_result.bytes_per_hop = hash_size;
            _trace_result.final_snr     = packet ? packet->_snr : 0;
            _trace_result.duration_ms   = (uint32_t)(millis() - _trace_sent_at_ms);

            if (path_hashes && hops > 0) {
                memcpy(_trace_result.path_hashes, path_hashes,
                       (size_t)hops * hash_size);
            }
            if (path_snrs && hops > 0) {
                memcpy(_trace_result.path_snrs, path_snrs, hops);
            }

            _trace_dirty = true;
            _trace_pending_tag  = 0;  // consume — won't re-match
            _trace_pending_auth = 0;

            printf("Meck: onTraceRecv MATCH tag=0x%08X hops=%u hash_sz=%u "
                   "final_snr=%d dur=%ums\n",
                   (unsigned)tag, (unsigned)hops, (unsigned)hash_size,
                   (int)_trace_result.final_snr,
                   (unsigned)_trace_result.duration_ms);
        } else if (_ping_pending_tag != 0 && tag == _ping_pending_tag) {
            // Ping response (single-hop trace used as zero-hop ping)
            uint8_t hops = path_len & 63;

            _ping_result.duration_ms = (uint32_t)(millis() - _ping_sent_at_ms);
            _ping_result.snr_there   = (hops > 0 && path_snrs)
                                     ? (int8_t)path_snrs[0] : 0;
            _ping_result.snr_back    = packet ? packet->_snr : 0;
            strncpy(_ping_result.target_name, _ping_target_name,
                    sizeof(_ping_result.target_name) - 1);
            _ping_result.target_name[sizeof(_ping_result.target_name) - 1] = '\0';

            _ping_dirty = true;
            _ping_pending_tag  = 0;
            _ping_pending_auth = 0;

            printf("Meck: onTraceRecv PING MATCH tag=0x%08X dur=%ums "
                   "snr_there=%.2fdB snr_back=%.2fdB\n",
                   (unsigned)tag, (unsigned)_ping_result.duration_ms,
                   (float)_ping_result.snr_there / 4.0f,
                   (float)_ping_result.snr_back / 4.0f);
        } else {
            printf("Meck: onTraceRecv ignored tag=0x%08X (pending=0x%08X)\n",
                   (unsigned)tag, (unsigned)_trace_pending_tag);
        }

        if (_mutex) xSemaphoreGive(_mutex);
    }

    // ---- onRawDataRecv ----
    //
    // Fires for PAYLOAD_TYPE_RAW_CUSTOM (0x0F) packets. Voice data uses
    // magic byte 0x56, fetch requests use 0x72. Stash into pending rings
    // for the LVGL task to drain via MeckVoice.
    void onRawDataRecv(mesh::Packet* pkt) override {
        if (!pkt || pkt->payload_len < 1) return;
        // Every raw packet also goes to the app (PUSH_CODE_RAW_DATA), as Meck
        meck_companion_push_raw_data((int8_t)(_radio->getLastSNR() * 4),
                                     (int8_t)(_radio->getLastRSSI()),
                                     pkt->payload, pkt->payload_len);
        uint8_t magic = pkt->payload[0];

        if (magic == VOICE_PKT_MAGIC || magic == VOICE_FETCH_MAGIC) {
            printf("Meck: onRawDataRecv magic=0x%02X len=%u\n",
                   magic, (unsigned)pkt->payload_len);

            xSemaphoreTake(_mutex, portMAX_DELAY);
            PendingVoicePacket& slot = _pending_voice_pkt[_pending_voice_pkt_head];
            slot.valid = true;
            slot.len = (uint8_t)(pkt->payload_len > 184 ? 184 : pkt->payload_len);
            memcpy(slot.data, pkt->payload, slot.len);
            _pending_voice_pkt_head = (_pending_voice_pkt_head + 1) % P4_PENDING_VOICE_PKT_RING;
            if (_pending_voice_pkt_count < P4_PENDING_VOICE_PKT_RING) {
                _pending_voice_pkt_count++;
            } else {
                _pending_voice_pkt_tail = (_pending_voice_pkt_tail + 1) % P4_PENDING_VOICE_PKT_RING;
                printf("Meck: voice pkt ring full, dropping oldest\n");
            }
            xSemaphoreGive(_mutex);
        }
    }

private:
    P4RTCClock& _rtc_ref;
    P4DataStore* _store;
    P4NodePrefs* _prefs;

    // Rx Log ring buffer (PSRAM, size P4_RXLOG_SIZE). RAM only.
    P4RxLogEntry* _rxlog;
    int _rxlog_head;                 // index where the next entry will be written
    int _rxlog_count;                // number of valid entries (<= P4_RXLOG_SIZE)
    volatile uint32_t _rxlog_seq;    // bumped on every ring change (screen refresh check)
    SemaphoreHandle_t _rxlog_mutex;

    P4ChannelMessage* _msgs_ch[MAX_GROUP_CHANNELS];
    int _msg_count_ch[MAX_GROUP_CHANNELS];
    int _msg_newest_ch[MAX_GROUP_CHANNELS];
    volatile int _msg_unread_ch[MAX_GROUP_CHANNELS];
    volatile bool _msg_dirty;

    P4RecentHeard _recent[P4_RECENT_HEARD_SIZE];
    int _recent_count;
    int _recent_newest;
    volatile bool _recent_dirty;

    // Advert path cache — populated in onAdvertRecv, queried by
    // CMD_GET_ADVERT_PATH (42) from the companion app.
    P4AdvertPath _advert_paths[P4_ADVERT_PATH_TABLE_SIZE];

    // Active discovery ring + window state. _discovered[] is a flat
    // array (not a circular ring like _recent[]); we just walk it and
    // overwrite the oldest entry when full. _discovery_active flips
    // false either when the window timer expires (loop()) or stopDiscovery()
    // is called explicitly. _discovery_dirty lets the UI poll for "should
    // I redraw?" rather than refresh on every loop tick. _discovery_tag
    // is the per-scan random ID echoed back by responders so we can
    // ignore stale replies from previous scans.
    DiscoveredNode _discovered[P4_DISCOVERED_SIZE];
    int _discovered_count;
    bool _discovery_active;
    unsigned long _discovery_start_ms;
    uint32_t _discovery_tag;
    volatile bool _discovery_dirty;

    bool _contacts_save_pending;
    unsigned long _contacts_save_at;

    // ---- Trace path state ----
    // Set by traceMarkSent() before the UI calls sendDirect(); cleared
    // when onTraceRecv() matches the tag (or when the UI calls
    // traceClearPending() on screen exit). _trace_dirty flips true the
    // moment a matching response is captured; the UI's poll
    // (consumeTraceResult) consumes it. All accesses under _mutex.
    uint32_t      _trace_pending_tag  = 0;
    uint32_t      _trace_pending_auth = 0;
    unsigned long _trace_sent_at_ms   = 0;
    volatile bool _trace_dirty        = false;
    MeckTraceResult _trace_result{};

    // ---- Ping state (single-hop trace used as zero-hop ping) ----
    // Same pattern as trace state. Separate so pings don't conflict
    // with the Trace Path screen.
    uint32_t      _ping_pending_tag  = 0;
    uint32_t      _ping_pending_auth = 0;
    unsigned long _ping_sent_at_ms   = 0;
    volatile bool _ping_dirty        = false;
    MeckPingResult _ping_result{};
    char          _ping_target_name[32] = {};

    // ---- Pending channel invites (RAM-only) ----
    PendingChannelInvite _pendingInvites[MAX_PENDING_INVITES] = {};

    // Last millis() at which Meck::loop() called ensureIdentityOnSD().
    // Spaced 5 seconds apart so the periodic SD-mount probe doesn't run
    // on every loop iteration. Once the data store reports backup done
    // (its internal pending flag clears), the call becomes a cheap bool
    // check and the throttle stops mattering.
    unsigned long _last_identity_sd_check = 0;

    SemaphoreHandle_t _mutex;

    // ---- Pending DM receive ring ----
    // Filled by onMessageRecv on meck_task, drained by UI thread via
    // drainPendingDM(). Sized for ~8 messages of burst buffering.
    // Overwrite policy on full: drop oldest unread (same as channel ring
    // wraps over oldest persisted slot).
    PendingDMRecv _pending_dm_recv[P4_PENDING_DM_RING] = {};
    int  _pending_dm_head  = 0;  // next slot to write (producer)
    int  _pending_dm_tail  = 0;  // next slot to read  (consumer)
    int  _pending_dm_count = 0;
#if MECK_BLE_ENABLED
    volatile uint32_t _dm_seq_in  = 0;   // see getDMSeqIn()
    volatile uint32_t _dm_seq_out = 0;   // see getDMSeqOut()
#endif

    // ---- Pending room post receive ring (Piece B) ----
    // Same shape as the DM ring. Filled by onSignedMessageRecv on
    // meck_task, drained by UI thread via drainPendingPost().
    PendingPostRecv _pending_post_recv[P4_PENDING_POST_RING] = {};
    int  _pending_post_head  = 0;
    int  _pending_post_tail  = 0;
    int  _pending_post_count = 0;

    // ---- Pending voice envelope ring (VE3 DMs) ----
    PendingVoiceEnvelope _pending_voice_env[P4_PENDING_VOICE_ENV_RING] = {};
    int  _pending_voice_env_head  = 0;
    int  _pending_voice_env_tail  = 0;
    int  _pending_voice_env_count = 0;

    // ---- Pending voice data packet ring (0x56 raw packets) ----
    PendingVoicePacket _pending_voice_pkt[P4_PENDING_VOICE_PKT_RING] = {};
    int  _pending_voice_pkt_head  = 0;
    int  _pending_voice_pkt_tail  = 0;
    int  _pending_voice_pkt_count = 0;

    // ---- Voice by flood: handlers set by meck_app.cpp ----
    VoiceChannelHandler  _voiceChanHandler = nullptr;
    VoiceRequestHandler  _voiceReqHandler  = nullptr;
    VoiceResponseHandler _voiceRespHandler = nullptr;

    // ---- Pending picture chunk ring ----
    PendingPicChunk _pending_pic_chunk[P4_PENDING_PIC_RING] = {};
    int  _pending_pic_head  = 0;
    int  _pending_pic_tail  = 0;
    int  _pending_pic_count = 0;

    // ---- Expected-ACK tracking table for outgoing DMs ----
    // Direct port of upstream MyMesh's circular ack table. Each entry
    // records an outgoing DM that's awaiting a delivery ACK from the
    // recipient. processAck() walks this table on incoming ACKs and
    // matches by expected_ack value.
    //
    // Sized 8: rare for more than a handful of DMs to be in flight at
    // once. When full, the oldest entry rolls over and its delivery
    // status becomes "unknown" (the UI will leave the bubble showing
    // "pending" until the timeout window expires).
    //
    // Piece 5 wires this up to UI status indicators; for now it's
    // populated but processAck() still returns NULL.
    static constexpr int EXPECTED_ACK_TABLE_SIZE = 8;
    struct ExpectedAckEntry {
        unsigned long msg_sent_millis;
        uint32_t      expected_ack;
        ContactInfo*  contact;
        uint32_t      est_timeout_ms;
        bool          acked;
    };
    ExpectedAckEntry _expected_ack_table[EXPECTED_ACK_TABLE_SIZE] = {};
    int _next_ack_idx = 0;

    // ---- Repeater Admin session state ----
    // Lifetime: from a successful uiLoginToRepeater through to the back
    // button or a fresh login on a different contact. Cleared by
    // clearAdminSession() on session end or login failure.
    int      _admin_contact_idx     = -1;
    bool     _admin_is_admin        = false;
    uint8_t  _admin_permissions     = 0;
    uint8_t  _admin_fw_ver_level    = 0;
    uint32_t _admin_clock_at_login  = 0;

    // ---- Pending correlation handles for in-flight admin requests ----
    // _pending_login_pk holds the first 4 bytes of the contact pub_key
    // we're waiting on a login response from (mirrors upstream MyMesh's
    // matching approach since sendLogin doesn't return a tag).
    // _pending_status_tag and _pending_telemetry_tag hold the tag
    // returned by sendRequest. All three are cleared on dispatch in
    // onContactResponse so a late retransmit can't double-dispatch.
    uint32_t _pending_login_pk      = 0;
    uint32_t _pending_status_tag    = 0;
    uint32_t _pending_telemetry_tag = 0;

    // ---- Companion-side admin pending state ----
    // Parallel to _pending_login_pk / _pending_status_tag, used exclusively
    // for the companion app's repeater admin flow. Kept separate so the
    // on-device Repeater Admin screen and the companion app each have
    // their own independent session and neither one's responses can be
    // captured by the other. _companion_pending_login_pk holds the 4-byte
    // pub_key prefix during a login round-trip; _companion_pending_status_tag
    // holds the sendRequest tag during a status round-trip. Both clear on
    // dispatch in onContactResponse.
    uint32_t _companion_pending_login_pk   = 0;
    uint32_t _companion_pending_status_tag = 0;
    uint32_t _companion_pending_binary_tag = 0;
    // Tags of the app's pending telemetry (39) and path discovery (52) requests
    uint32_t _companion_pending_telemetry_tag = 0;
    uint32_t _companion_pending_discovery_tag = 0;

#if MECK_BLE_GARMIN
    // Garmin watch "Heard by": recent channel sends and their echoes
    P4SentTrack _sent_track[P4_SENT_TRACK_SIZE] = {};
    int _sent_track_idx = 0;   // next slot in the circular buffer
#endif

    // ---- Neighbours pagination state ----
    // _pending_neighbours_tag matches REQ_TYPE_GET_NEIGHBOURS replies
    // the same way _pending_status_tag matches status replies. The
    // _offset and _prefix_len fields are remembered from the most
    // recent send so the response parser knows where to place the
    // page and how many bytes of pubkey it'll find per entry.
    uint32_t _pending_neighbours_tag        = 0;
    uint16_t _pending_neighbours_offset     = 0;
    uint8_t  _pending_neighbours_prefix_len = 0;

    // ---- CLI command bookkeeping ----
    // CLI replies don't carry a tag we can match against. Instead we
    // gate onCommandDataRecv on _cli_response_pending, which is set
    // true by uiSendCliCommand and cleared on first matching reply.
    // _last_cli_sent_ms / _last_cli_timeout_ms are for the UI to drive
    // the "Sending..." countdown — Meck itself doesn't use them.
    bool          _cli_response_pending = false;
    unsigned long _last_cli_sent_ms     = 0;
    uint32_t      _last_cli_timeout_ms  = 0;

    // ---- Pending admin response rings ----
    // Same producer (mesh task) / consumer (LVGL task) model as the DM
    // ring. Sized 2: admin responses are single-shot and the LVGL drain
    // runs every 500ms, so the ring just absorbs a response that lands
    // between two LVGL ticks rather than buffering bursts.
    PendingAdminLogin     _pending_admin_login    [P4_PENDING_ADMIN_RING] = {};
    int _pending_admin_login_head  = 0;
    int _pending_admin_login_tail  = 0;
    int _pending_admin_login_count = 0;

    PendingAdminStatus    _pending_admin_status   [P4_PENDING_ADMIN_RING] = {};
    int _pending_admin_status_head  = 0;
    int _pending_admin_status_tail  = 0;
    int _pending_admin_status_count = 0;

    PendingAdminCli       _pending_admin_cli      [P4_PENDING_ADMIN_RING] = {};
    int _pending_admin_cli_head  = 0;
    int _pending_admin_cli_tail  = 0;
    int _pending_admin_cli_count = 0;

    PendingAdminTelemetry _pending_admin_telemetry[P4_PENDING_ADMIN_RING] = {};
    int _pending_admin_telemetry_head  = 0;
    int _pending_admin_telemetry_tail  = 0;
    int _pending_admin_telemetry_count = 0;

    PendingAdminNeighbours _pending_admin_neighbours[P4_PENDING_ADMIN_RING] = {};
    int _pending_admin_neighbours_head  = 0;
    int _pending_admin_neighbours_tail  = 0;
    int _pending_admin_neighbours_count = 0;

    // ---- Self-echo dedup ----
    // When we send a channel message, the dispatcher hands the packet to the
    // radio but does NOT seed the seen-table with our originated packet hash.
    // Other nodes relay our message via flood; those flood-relayed copies
    // bounce back to us with different packet hashes (path field changes at
    // each hop), so dispatcher dedup misses them. Without UI-level dedup we
    // see our own message multiple times in the channel history.
    //
    // Track recent outgoing (timestamp, channel) pairs and drop matches in
    // onChannelMessageRecv. Collision risk: another node sends on same
    // channel at same epoch second, their message gets dropped. Acceptable
    // at our mesh size.
    static const int RECENT_OUTGOING_RING = 8;
    uint32_t _recent_outgoing_ts[RECENT_OUTGOING_RING] = {0};
    uint8_t  _recent_outgoing_ch[RECENT_OUTGOING_RING] = {0};
    int      _recent_outgoing_idx = 0;

    bool isOurOwnEcho(uint32_t ts, uint8_t ch_idx) const {
        for (int i = 0; i < RECENT_OUTGOING_RING; i++) {
            if (_recent_outgoing_ts[i] == ts && _recent_outgoing_ch[i] == ch_idx) {
                return true;
            }
        }
        return false;
    }

    // ---- Default channels (used on first boot only) ----

    // Canonical fixed secret for the network-wide Public channel. Used by
    // every MeshCore-compatible node — DO NOT derive it from the channel
    // name. Hashing "#public" or "public" produces a unique-to-this-device
    // secret that no peer can decrypt.
    static const uint8_t* publicChannelSecret() {
        static const uint8_t PUBLIC_SECRET[16] = {
            0x8b, 0x33, 0x87, 0xe9, 0xc5, 0xcd, 0xea, 0x6a,
            0xc9, 0xe5, 0xed, 0xba, 0xa1, 0x15, 0xcd, 0x72,
        };
        return PUBLIC_SECRET;
    }

    void setupDefaultChannels() {
        printf("Meck: no stored channels — creating defaults\n");

        // Slot 0: Public — literal canonical secret, NOT a hash.
        {
            ChannelDetails ch;
            memset(&ch, 0, sizeof(ch));
            strncpy(ch.name, "Public", sizeof(ch.name) - 1);
            memcpy(ch.channel.secret, publicChannelSecret(), 16);
            setChannel(0, ch);
        }

        // Slots 1+: hashtag channels — first 16 bytes of SHA-256(name) is
        // the secret, with the leading '#' included. Matches createChannel()
        // and the rest of the AU mesh.
        const char* hashed_defaults[] = { "#test" };
        const int n_hashed = (int)(sizeof(hashed_defaults) / sizeof(hashed_defaults[0]));
        for (int i = 0; i < n_hashed; i++) {
            ChannelDetails ch;
            memset(&ch, 0, sizeof(ch));
            strncpy(ch.name, hashed_defaults[i], sizeof(ch.name) - 1);

            uint8_t hash[32];
            mesh::Utils::sha256(hash, 32,
                (const uint8_t*)hashed_defaults[i], strlen(hashed_defaults[i]));
            memcpy(ch.channel.secret, hash, 16);

            setChannel(i + 1, ch);
        }
    }

    // One-shot self-healing migration. Call from begin() after loadChannels()
    // so existing devices with the old (broken) Public secret get fixed in
    // place without losing custom channels like #ivy. Idempotent — safe to
    // run every boot.
    void migrateChannelSecrets() {
        bool dirty = false;
        for (uint8_t i = 0; i < MAX_GROUP_CHANNELS; i++) {
            ChannelDetails ch;
            if (!getChannel(i, ch) || ch.name[0] == '\0') continue;

            // Match "public" or "#public", case-insensitive — covers both
            // legacy hashed-name layout and the new literal-secret one.
            if (strcasecmp(ch.name, "public")  == 0 ||
                strcasecmp(ch.name, "#public") == 0) {
                if (memcmp(ch.channel.secret, publicChannelSecret(), 16) != 0) {
                    memcpy(ch.channel.secret, publicChannelSecret(), 16);
                    memset(ch.channel.secret + 16, 0, 16);  // 128-bit mode
                    setChannel(i, ch);
                    printf("Meck: migrated Public channel secret at slot %d "
                           "(name='%s')\n", i, ch.name);
                    dirty = true;
                }
            }
        }
        if (dirty) saveChannels();
    }
};