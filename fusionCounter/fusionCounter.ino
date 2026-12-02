/*
    Door counter fusing the MLX90640 thermal camera and the LD2450 radar.

    The radar decides THAT someone crossed and WHICH WAY. The thermal camera
    decides HOW MANY people were really there.

    Radar crossings that happen close together are resolved as one group, once
    MATCH_WINDOW_MS passes with no new radar crossing. The thermal frames from
    MATCH_WINDOW_MS before the group to MATCH_WINDOW_MS after it are checked:

      - No thermal blob in the door band: the radar crossings are ghosts and
        dropped (set COUNT_UNMATCHED_RADAR to 1 to count them instead).
      - The thermal camera says "2 people" when some frame has at least
        MULTI_PERSON_BLOBS blobs. A person fills most of the frame, so total
        heat and blob size barely change with a second person (they are
        still logged for tuning).
      - Same-direction radar crossings closer than RADAR_DUP_MS: one person
        reported twice by the radar; the extras are dropped. Farther apart they
        are separate people (close walkers, a pushed wheelchair).
      - Fewer radar crossings than estimated people, all in one direction
        (side by side): the radar merged them, so the missing people are added.
      - With USE_OPPOSITE_RULE, if radar tracks were moving in opposite
        directions near the door and only one crossing came out, the missing
        opposite crossing is added (off by default: it misfired on close pairs).
      - Crossings in opposite directions are never cancelled against each other,
        so walking part way in and back out nets to zero.

    One person's heat is learned from the first single-person walks (keep the
    first LEARN_WALKS walks single file) unless PERSON_HEAT is set.

    If the thermal camera is missing or still learning its background, radar
    crossings are counted directly.

    Wiring (ESP32): LD2450 TX -> GPIO3, MLX90640 SDA/SCL -> GPIO21/22.
    Unpower the radar while uploading: it drives the same line as the USB chip.
*/

#include <Arduino.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include "LD2450.h"
#include "DoorCounter.h"
#include "ThermalCounter.h"
#include "WirelessCommunication.h"
#include "sharedVariable.h"
#include "Preferences.h"

// --- Wi-Fi & Server Configuration ---
const char* ssid = "MWireless";
const char* password = "YOUR_WIFI_PASSWORD";
const char* serverUrl = "http://your-central-server.local/api/occupancy";
const bool ENABLE_WIFI = true;

#define RADAR_RX_PIN 3
#define RADAR_TX_PIN -1
#define LED_PIN 2
#define BUTTON_PIN 0

// --- Fusion tuning ---
#define MATCH_WINDOW_MS        1000  // radar crossings closer than this form one group; also the thermal look-around
#define COUNT_UNMATCHED_RADAR  0     // 1 = also count radar crossings with no thermal blob nearby
#define PERSON_HEAT            0.0f  // one person's peak heat (sum of °C above background); 0 = learn it
#define LEARN_WALKS            3     // single-person walks averaged before heat is used to count people
#define RADAR_DUP_MS           550   // same-direction radar crossings closer than this are one person
                                     // (single walkers' reflection ghosts: up to ~510 ms; real pairs: 600+ ms)
#define EXTRA_PERSON_RATIO     0.6f  // heat of N + this many people rounds up to N+1 (1.6x one person = 2 people)
#define MULTI_PERSON_BLOBS     3     // this many blobs in one frame means 2 people (single walkers split into at most 2)
#define USE_RADAR_MULTI        0     // 1 = count radar targets as people (off: single walkers make a reflection ghost 1.2-1.6 m away)
#define RADAR_MULTI_FRAMES     3     // radar must show several targets this many frames in a row (~100 ms each)
#define RADAR_MULTI_MIN_SEP_MM 400   // ... at least this far apart, so one body's double reflection doesn't count
#define USE_OPPOSITE_RULE      0     // 1 = add the missing crossing when radar tracks move in opposite directions
#define OPPOSITE_SPEED_MM_S    300   // radar tracks faster than this, in opposite directions, mean people passing
#define OPPOSITE_RANGE_MM      1500  // ... if both are within this distance of the door line

// Thermal door band: only pixels/blobs in this range on the axis ACROSS the door width
// (rows when ThermalCounter's TRAVEL_ALONG_COLS = 1) count. 0..23 is the whole frame;
// narrow it using the debug stream's blob [col,row] values to ignore people beside the door.
#define THERMAL_DOOR_MIN       0.0f
#define THERMAL_DOOR_MAX       23.0f

LD2450 radar;
DoorCounter radarCounter;
bool thermalOk = false;
bool debugStream = false;

uint32_t entries = 0, exits = 0;
int32_t occupancy = 0;
uint32_t ghostsRejected = 0;
uint32_t duplicatesRejected = 0;
uint32_t mergesAdded = 0;

float personHeat = PERSON_HEAT;
uint8_t heatSamples = 0;
uint32_t lastRadarOppositeMs = 0;

// Radar frames where it reported several separate targets at once.
uint8_t radarMultiStreak = 0;
uint32_t lastRadarMultiMs = 0;
uint8_t lastRadarMultiCount = 0;
int32_t lastRadarMultiSepMm = 0;
char lastRadarMultiPos[64] = "";   // "(x,y) (x,y)" of those targets, mm

struct PendingEvent {
    bool used;
    int8_t dir;
    uint8_t id;
    uint32_t ms;
    int16_t y;   // radar range (distance from the sensor) at the crossing, mm
};

static const uint8_t kQueueLen = 8;
PendingEvent radarQueue[kQueueLen];

// Per-frame thermal summary, kept for a few seconds to resolve radar groups.
struct ThermalStat {
    uint32_t ms;
    float maxDelta;
    uint16_t maxRegion;
    uint8_t blobs;      // blobs centered in the door band
    uint16_t areas[3];  // largest blob areas in the door band (px), descending
    float heat;         // total heat above background in the door band
    uint16_t fgArea;    // warm pixels in the door band
};
static const uint8_t kStatLen = 64;
ThermalStat thermalStats[kStatLen];
uint8_t statHead = 0;

// What the thermal camera saw over a time range.
struct ThermalSummary {
    bool anyBlob;
    uint8_t maxBlobs;        // most blobs in a single frame
    float peakHeat;
    uint16_t peakFgArea;     // warm pixels in the peak-heat frame
    uint16_t peakAreas[3];   // blob areas in the peak-heat frame
    float maxDelta;
    uint16_t maxRegion;
};

// WiFi variables and function stubs
uint32_t is_pressed();
void init_non_vol_storage();
void update_non_vol_count();
void update_button_count();
volatile shared_uint32 x;
Preferences nonVol;//used to store the count in nonvolatile memory

void recordThermalStat() {
    ThermalStat s = {};
    s.ms = millis();
    s.maxDelta = ThermalCounter::maxDelta();
    s.maxRegion = ThermalCounter::maxRegion();
    for (int i = 0; i < ThermalCounter::blobCount(); i++) {
        const ThermalCounter::Blob& b = ThermalCounter::blob(i);
        if (b.cy < THERMAL_DOOR_MIN || b.cy > THERMAL_DOOR_MAX) continue;
        s.blobs++;
        uint16_t a = b.area;
        for (int k = 0; k < 3; k++) {
            if (a > s.areas[k]) { uint16_t tmp = s.areas[k]; s.areas[k] = a; a = tmp; }
        }
    }
    s.heat = ThermalCounter::heatInBand(THERMAL_DOOR_MIN, THERMAL_DOOR_MAX, &s.fgArea);
    thermalStats[statHead] = s;
    statHead = (statHead + 1) % kStatLen;
}

ThermalSummary summarizeThermal(uint32_t fromMs, uint32_t toMs) {
    ThermalSummary sum = {};
    for (uint8_t i = 0; i < kStatLen; i++) {
        const ThermalStat& s = thermalStats[i];
        if (s.ms == 0 || (int32_t)(s.ms - fromMs) < 0 || (int32_t)(toMs - s.ms) < 0) continue;
        if (s.blobs > 0) sum.anyBlob = true;
        if (s.blobs > sum.maxBlobs) sum.maxBlobs = s.blobs;
        if (s.heat > sum.peakHeat) {
            sum.peakHeat = s.heat;
            sum.peakFgArea = s.fgArea;
            memcpy(sum.peakAreas, s.areas, sizeof(sum.peakAreas));
        }
        if (s.maxDelta > sum.maxDelta) sum.maxDelta = s.maxDelta;
        if (s.maxRegion > sum.maxRegion) sum.maxRegion = s.maxRegion;
    }
    return sum;
}

bool personHeatKnown() {
    return PERSON_HEAT > 0 || heatSamples >= LEARN_WALKS;
}

uint8_t estimatePeople(float heat) {
    if (!personHeatKnown() || personHeat <= 0) return 1;
    int n = (int)(heat / personHeat + (1.0f - EXTRA_PERSON_RATIO));
    if (n < 1) n = 1;
    if (n > 4) n = 4;
    return (uint8_t)n;
}

// Learn one person's heat from groups that look like a single person.
void learnPersonHeat(float heat) {
    if (PERSON_HEAT > 0 || heat <= 0) return;
    if (heatSamples < LEARN_WALKS) {
        personHeat = (personHeat * heatSamples + heat) / (heatSamples + 1);
        heatSamples++;
        if (heatSamples == LEARN_WALKS)
            Serial.printf("Learned one person's heat: %.0f (set PERSON_HEAT to this to skip learning)\n", personHeat);
    } else if (heat < personHeat * (1.0f + EXTRA_PERSON_RATIO)) {
        personHeat = 0.9f * personHeat + 0.1f * heat;
    }
}

// Two radar tracks moving opposite ways near the door means people passing each other.
void checkRadarOpposite() {
    const DoorCounter::Config& cfg = radarCounter.config();
    bool pos = false, neg = false;
    for (uint8_t i = 0; i < DoorCounter::kMaxTracks; i++) {
        const DoorCounter::Track& t = radarCounter.track(i);
        if (!t.active || millis() - t.lastSeenMs > 300) continue;
        if (abs(t.x - cfg.lineMm) > OPPOSITE_RANGE_MM) continue;
        if (t.vx > OPPOSITE_SPEED_MM_S) pos = true;
        if (t.vx < -OPPOSITE_SPEED_MM_S) neg = true;
    }
    if (pos && neg) lastRadarOppositeMs = millis();
}

// Two or more radar targets in the region of interest, far enough apart to be
// different bodies, for RADAR_MULTI_FRAMES frames in a row means that many people.
void checkRadarMulti() {
    const DoorCounter::Config& cfg = radarCounter.config();
    int16_t xs[LD2450::kMaxTargets], ys[LD2450::kMaxTargets];
    uint8_t n = 0;
    for (uint8_t i = 0; i < LD2450::kMaxTargets; i++) {
        const LD2450::Target& t = radar.target(i);
        if (!t.valid || t.x < cfg.xMinMm || t.x > cfg.xMaxMm || t.y < cfg.yMinMm || t.y > cfg.yMaxMm) continue;
        xs[n] = t.x;
        ys[n] = t.y;
        n++;
    }
    int32_t maxSep = 0;
    for (uint8_t i = 0; i < n; i++) {
        for (uint8_t j = i + 1; j < n; j++) {
            int32_t dx = xs[i] - xs[j], dy = ys[i] - ys[j];
            int32_t sep = (int32_t)sqrtf((float)(dx * dx + dy * dy));
            if (sep > maxSep) maxSep = sep;
        }
    }
    if (n >= 2 && maxSep >= RADAR_MULTI_MIN_SEP_MM) {
        if (++radarMultiStreak >= RADAR_MULTI_FRAMES) {
            lastRadarMultiMs = millis();
            lastRadarMultiCount = n;
            lastRadarMultiSepMm = maxSep;
            int len = 0;
            for (uint8_t i = 0; i < n && len < (int)sizeof(lastRadarMultiPos) - 16; i++)
                len += snprintf(lastRadarMultiPos + len, sizeof(lastRadarMultiPos) - len, "%s(%d,%d)", i ? " " : "", xs[i], ys[i]);
        }
    } else {
        radarMultiStreak = 0;
    }
}

void sendOccupancyUpdate(int count);

// ---------------- LED feedback: entry = one long blink, exit = two short ----------------
const uint16_t BLINK_ENTER[] = {400};
const uint16_t BLINK_EXIT[] = {120, 120, 120};
const uint16_t* blinkPattern = nullptr;
uint8_t blinkLen = 0;
uint8_t blinkStep = 0;
uint32_t blinkStepStart = 0;

void startBlink(const uint16_t* pattern, uint8_t len) {
    blinkPattern = pattern;
    blinkLen = len;
    blinkStep = 0;
    blinkStepStart = millis();
    digitalWrite(LED_PIN, HIGH);
}

void updateBlink() {
    if (!blinkPattern) return;
    if (millis() - blinkStepStart < blinkPattern[blinkStep]) return;
    blinkStepStart = millis();
    if (++blinkStep >= blinkLen) {
        blinkPattern = nullptr;
        digitalWrite(LED_PIN, LOW);
        return;
    }
    digitalWrite(LED_PIN, (blinkStep % 2 == 0) ? HIGH : LOW);
}

// ---------------- Counting ----------------
void countEvent(int8_t dir, const char* source) {
    if (dir > 0) {
        entries++;
        occupancy++;
        startBlink(BLINK_ENTER, sizeof(BLINK_ENTER) / sizeof(BLINK_ENTER[0]));
    } else {
        exits++;
        if (occupancy > 0) occupancy--;
        startBlink(BLINK_EXIT, sizeof(BLINK_EXIT) / sizeof(BLINK_EXIT[0]));
    }
    Serial.printf("[%8.2fs] %s (%s) | In: %lu  Out: %lu  Occupancy: %ld\n",
                  millis() / 1000.0f, dir > 0 ? "ENTERED" : "EXITED ", source,
                  (unsigned long)entries, (unsigned long)exits, (long)occupancy);
    if (ENABLE_WIFI) {
        update_button_count();//update shared variable x (shared with WiFi task)
        update_non_vol_count();//updates nonvolatile count 
    } //sendOccupancyUpdate(occupancy);
}

bool thermalActive() {
    return thermalOk && ThermalCounter::backgroundReady();
}

void resolveFusion(bool force = false);

void onRadarEvent(DoorCounter::Event ev, const DoorCounter::Track& t, const DoorCounter&) {
    int8_t dir = ev == DoorCounter::ENTERED ? 1 : -1;
    if (debugStream) Serial.printf("[%8.2fs]   radar track %u crossed %s\n", millis() / 1000.0f, t.id, dir > 0 ? "IN" : "OUT");
    if (!thermalActive()) {
        countEvent(dir, "radar only, thermal not ready");
        return;
    }
    for (int attempt = 0; attempt < 2; attempt++) {
        for (uint8_t i = 0; i < kQueueLen; i++) {
            if (radarQueue[i].used) continue;
            radarQueue[i] = PendingEvent{true, dir, t.id, millis(), t.y};
            return;
        }
        resolveFusion(true);
    }
}

void onThermalCrossing(int8_t dir, uint8_t id) {
    if (debugStream) Serial.printf("[%8.2fs]   thermal track %u crossed %s (not counted)\n", millis() / 1000.0f, id, dir > 0 ? "IN" : "OUT");
}

// Resolve the pending group of radar crossings once it has been quiet for
// MATCH_WINDOW_MS (so the thermal frames after the last crossing are in).
void resolveFusion(bool force) {
    // Pending crossings, oldest first.
    PendingEvent ev[kQueueLen];
    uint8_t n = 0;
    for (uint8_t i = 0; i < kQueueLen; i++) {
        if (!radarQueue[i].used) continue;
        uint8_t j = n++;
        while (j > 0 && (int32_t)(ev[j - 1].ms - radarQueue[i].ms) > 0) { ev[j] = ev[j - 1]; j--; }
        ev[j] = radarQueue[i];
    }
    if (n == 0) return;
    uint32_t oldest = ev[0].ms, newest = ev[n - 1].ms;
    if (!force && millis() - newest <= MATCH_WINDOW_MS) return;
    memset(radarQueue, 0, sizeof(radarQueue));

    // Same-direction crossings closer than RADAR_DUP_MS are one person seen twice
    // by the radar; farther apart they are separate people walking close together.
    uint8_t radarIn = 0, radarOut = 0, distinctIn = 0, distinctOut = 0;
    uint32_t lastIn = 0, lastOut = 0;
    char timeline[96];
    int tl = 0;
    timeline[0] = '\0';
    for (uint8_t i = 0; i < n; i++) {
        if (ev[i].dir > 0) {
            if (radarIn == 0 || ev[i].ms - lastIn >= RADAR_DUP_MS) distinctIn++;
            radarIn++;
            lastIn = ev[i].ms;
        } else {
            if (radarOut == 0 || ev[i].ms - lastOut >= RADAR_DUP_MS) distinctOut++;
            radarOut++;
            lastOut = ev[i].ms;
        }
        if (tl < (int)sizeof(timeline) - 16)
            tl += snprintf(timeline + tl, sizeof(timeline) - tl, "%s%s@+%lums y=%d",
                           i ? " " : "", ev[i].dir > 0 ? "IN" : "OUT", (unsigned long)(ev[i].ms - oldest), ev[i].y);
    }

    uint32_t from = oldest - MATCH_WINDOW_MS, to = newest + MATCH_WINDOW_MS;
    ThermalSummary th = summarizeThermal(from, to);
    bool opposite = lastRadarOppositeMs != 0 &&
                    (int32_t)(lastRadarOppositeMs - from) >= 0 && (int32_t)(to - lastRadarOppositeMs) >= 0;

    if (!th.anyBlob) {
#if COUNT_UNMATCHED_RADAR
        for (uint8_t i = 0; i < radarIn; i++) countEvent(1, "radar only");
        for (uint8_t i = 0; i < radarOut; i++) countEvent(-1, "radar only");
#else
        ghostsRejected += radarIn + radarOut;
        Serial.printf("[%8.2fs] Radar IN %u / OUT %u ignored - no thermal blob in the door band "
                      "(thermal nearby: hottest +%.1fC, largest warm region %upx) | ghosts rejected %lu\n",
                      millis() / 1000.0f, radarIn, radarOut, th.maxDelta, th.maxRegion,
                      (unsigned long)ghostsRejected);
#endif
        return;
    }

    // A person under the camera fills most of the frame, so heat and blob size
    // barely change with a second person; the number of blobs does.
    uint8_t thermalPeople = th.maxBlobs >= MULTI_PERSON_BLOBS ? 2 : 1;
    bool radarMulti = lastRadarMultiMs != 0 &&
                      (int32_t)(lastRadarMultiMs - from) >= 0 && (int32_t)(to - lastRadarMultiMs) >= 0;
    uint8_t radarPeople = radarMulti ? lastRadarMultiCount : 1;
    uint8_t people = (USE_RADAR_MULTI && radarPeople > thermalPeople) ? radarPeople : thermalPeople;
    uint8_t in = distinctIn;
    uint8_t out = distinctOut;

    if (USE_OPPOSITE_RULE && opposite && in + out == 1) {
        // Radar lost one of two people passing each other.
        in = out = 1;
    } else if (!opposite && people > in + out) {
        // Radar merged people walking side by side.
        if (out == 0) in = people;
        else if (in == 0) out = people;
    }

    if (radarIn + radarOut == 1 && !opposite) learnPersonHeat(th.peakHeat);

    uint8_t dropped = (radarIn > in ? radarIn - in : 0) + (radarOut > out ? radarOut - out : 0);
    uint8_t added = (in > radarIn ? in - radarIn : 0) + (out > radarOut ? out - radarOut : 0);
    duplicatesRejected += dropped;
    mergesAdded += added;
    char radarMultiInfo[112] = "";
    if (radarMulti) snprintf(radarMultiInfo, sizeof(radarMultiInfo), ", apart by %ldmm at %s%s",
                             (long)lastRadarMultiSepMm, lastRadarMultiPos, USE_RADAR_MULTI ? "" : " (not used)");
    Serial.printf("[%8.2fs] Group: radar IN %u / OUT %u [%s]%s | people: radar targets %u%s, thermal %u (%u blobs max)"
                  " -> %u | counting IN %u / OUT %u | duplicates dropped %lu, merged people added %lu\n",
                  millis() / 1000.0f, radarIn, radarOut, timeline, opposite ? " (radar saw opposite directions)" : "",
                  radarPeople, radarMultiInfo, thermalPeople, th.maxBlobs, people, in, out,
                  (unsigned long)duplicatesRejected, (unsigned long)mergesAdded);
    Serial.printf("           thermal: most blobs in one frame %u | at peak heat: warm area %upx, blobs [%u, %u, %u]px"
                  " | hottest +%.1fC, largest warm region %upx\n",
                  th.maxBlobs, th.peakFgArea, th.peakAreas[0], th.peakAreas[1], th.peakAreas[2],
                  th.maxDelta, th.maxRegion);

    for (uint8_t i = 0; i < in; i++) countEvent(1, "fused");
    for (uint8_t i = 0; i < out; i++) countEvent(-1, "fused");
}

// ---------------- Sensors ----------------
void pumpRadar() {
    updateBlink();
    if (radar.update()) {
        radarCounter.update(radar);
        checkRadarOpposite();
        checkRadarMulti();
    }
}

void printDebugFrame() {
    Serial.printf("[%8.2fs] radar:", millis() / 1000.0f);
    for (uint8_t i = 0; i < LD2450::kMaxTargets; ++i) {
        const LD2450::Target& t = radar.target(i);
        if (t.valid) Serial.printf(" [%d,%d %dcm/s]", t.x, t.y, t.speed);
    }
    Serial.print("  thermal blobs:");
    for (int i = 0; i < ThermalCounter::blobCount(); i++) {
        const ThermalCounter::Blob& b = ThermalCounter::blob(i);
        Serial.printf(" [%.1f,%.1f %upx +%.1fC]", b.cx, b.cy, b.area, b.peakDelta);
    }
    Serial.printf("  heat %.0f", ThermalCounter::heatInBand(THERMAL_DOOR_MIN, THERMAL_DOOR_MAX));
    Serial.print("  radar tracks:");
    for (uint8_t i = 0; i < DoorCounter::kMaxTracks; i++) {
        const DoorCounter::Track& t = radarCounter.track(i);
        if (t.active) Serial.printf(" #%u(x %d, vx %.0f)", t.id, t.x, t.vx);
    }
    Serial.println();
}

void printStatus() {
    Serial.printf("Radar frames: %lu (bad: %lu) | Thermal: %s | In: %lu  Out: %lu  Occupancy: %ld"
                  " | ghosts rejected %lu, duplicates dropped %lu, merged people added %lu\n",
                  (unsigned long)radar.frameCount(), (unsigned long)radar.badFrameCount(),
                  !thermalOk ? "MISSING" : (ThermalCounter::backgroundReady() ? "ok" : "learning"),
                  (unsigned long)entries, (unsigned long)exits, (long)occupancy,
                  (unsigned long)ghostsRejected, (unsigned long)duplicatesRejected,
                  (unsigned long)mergesAdded);
}

void resetCounts() {
    entries = exits = 0;
    occupancy = 0;
    ghostsRejected = duplicatesRejected = mergesAdded = 0;
    memset(radarQueue, 0, sizeof(radarQueue));
    radarCounter.reset();
    reset_button_count();
}

// BOOT button: tap = reset counts, hold 1-3 s = debug stream, hold > 3 s = swap in/out
void handleButton() {
    static bool wasDown = false;
    static uint32_t downSince = 0;
    bool down = digitalRead(BUTTON_PIN) == LOW;
    uint32_t now = millis();

    if (down && !wasDown) downSince = now;
    if (!down && wasDown) {
        uint32_t held = now - downSince;
        if (held < 50) {
            // bounce
        } else if (held < 1000) {
            resetCounts();
            Serial.println("Counts reset");
            printStatus();
        } else if (held < 3000) {
            debugStream = !debugStream;
            Serial.printf("Debug stream %s\n", debugStream ? "ON" : "OFF");
        } else {
            DoorCounter::Config c = radarCounter.config();
            c.insideIsPositive = !c.insideIsPositive;
            radarCounter.setConfig(c);
            resetCounts();
            Serial.println("Inside/outside swapped, counts reset");
        }
    }
    wasDown = down;
}

void setup() {
    Serial.begin(115200);
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);
    pinMode(BUTTON_PIN, INPUT_PULLUP);
    init_wifi_task();
    init_non_vol_count();//initializes nonvolatile memory and retrieves latest count
    INIT_SHARED_VARIABLE(x, occupancy);//init shared variable used to tranfer info to WiFi core

    delay(200);
    Serial.println("Fusion door counter (MLX90640 + LD2450)");

    // Radar on top of the door frame facing the floor, X axis along the walking
    // direction; the doorway is X = 0 and the room is +X. Y is the distance from
    // the sensor: people beside the door read farther than people under it, but
    // a seated (wheelchair) person also reads farther, so check one before
    // lowering yMaxMm.
    DoorCounter::Config cfg;
    cfg.axis = DoorCounter::AXIS_X;
    cfg.lineMm = 0;
    cfg.hysteresisMm = 150;
    cfg.insideIsPositive = true;
    cfg.xMinMm = -2500;
    cfg.xMaxMm = 2500;
    cfg.yMinMm = 150;
    cfg.yMaxMm = 2500;
    radarCounter.setConfig(cfg);
    radarCounter.onEvent(onRadarEvent);

    // Must come after Serial.begin(): this moves GPIO3 from UART0 to UART2.
    radar.begin(Serial2, RADAR_RX_PIN, RADAR_TX_PIN);

    thermalOk = ThermalCounter::begin();
    if (thermalOk) {
        ThermalCounter::onCrossing(onThermalCrossing);
        Serial.println("MLX90640 online. Learning background - keep the doorway clear...");
    } else {
        Serial.println("MLX90640 not detected - running radar only");
    }

    if (ENABLE_WIFI) {
        WiFi.begin(ssid, password);
        Serial.print("Connecting to Wi-Fi");
        while (WiFi.status() != WL_CONNECTED) {
            delay(500);
            Serial.print(".");
        }
        Serial.println("\nConnected! IP: " + WiFi.localIP().toString());
    }

    Serial.println("Ready. BOOT button: tap = reset counts, hold 1-3 s = debug stream, hold >3 s = swap in/out");
}

void loop() {
    handleButton();
    pumpRadar();

    if (thermalOk) {
        bool wasReady = ThermalCounter::backgroundReady();
        if (ThermalCounter::update(pumpRadar)) {
            if (!wasReady && ThermalCounter::backgroundReady()) Serial.println("Thermal background ready. Fusing.");
            if (ThermalCounter::backgroundReady()) recordThermalStat();
            if (debugStream) printDebugFrame();
        }
    } else if (debugStream) {
        static uint32_t lastPrinted = 0;
        if (radar.frameCount() - lastPrinted >= 10) {
            lastPrinted = radar.frameCount();
            printDebugFrame();
        }
    }

    resolveFusion();

    static uint32_t lastWarn = 0;
    if (millis() - radar.lastFrameMs() > 2000 && millis() - lastWarn > 2000) {
        lastWarn = millis();
        if (radar.bytesReceived() == 0) {
            Serial.println("No data from LD2450 - check 5V power, shared GND with ESP32, and LD2450 TX -> GPIO3 (RX0)");
        } else {
            Serial.printf("LD2450 sending data (%lu bytes) but no valid frames - check baud (256000) / signal quality\n",
                          (unsigned long)radar.bytesReceived());
        }
    }
}

// void sendOccupancyUpdate(int count) {
//     if (WiFi.status() == WL_CONNECTED) {
//         HTTPClient http;
//         http.begin(serverUrl);
//         http.addHeader("Content-Type", "application/json");
//         String payload = "{\"team\": 1, \"occupancy\": " + String(count) + "}";
//         http.POST(payload);
//         http.end();
//     }
// }

//initializes nonvolatile memory and retrieves latest count
void init_non_vol_count()
{
  nonVol.begin("nonVolData", false);//Create a “storage space” in the flash memory called "nonVolData" in read/write mode
  occupancy = 0; //nonVol.getUInt("occupancy", 0);//attempts to retrieve "count" from nonVolData, sets it 0 if not found
}

//updates nonvolatile memery with lates value of count
void update_non_vol_count()
{
  nonVol.putUInt("occupancy", occupancy);//write count to nonvolatile memory
}

//example code that updates a shared variable (which is printed to server)
//under the hood, this implementation uses a semaphore to arbitrate access to x.value
void update_button_count()
{
  //minimized time spend holding semaphore
  LOCK_SHARED_VARIABLE(x);
  x.value = occupancy;
  UNLOCK_SHARED_VARIABLE(x);   
}

void reset_button_count()
{
  LOCK_SHARED_VARIABLE(x);
  x.value = 0;
  UNLOCK_SHARED_VARIABLE(x);  
}
