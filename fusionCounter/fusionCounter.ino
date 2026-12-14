/*
  MLX90640 + LD2450 door counter.

  Radar says someone crossed and which way. Thermal says how many people
  were actually in the doorway. Crossings that land close together get
  grouped, then we look at the thermal frames around that group.

  If the camera is missing or still learning the background, we just
  count the radar crossings.

  Wiring: LD2450 TX -> IO17 (mmWave_TX_RX). IO16 is the other UART pin;
  we listen there too if IO17 stays quiet. MLX90640 SDA -> IO21, SCL -> IO22.
*/

#include <Arduino.h>
#include "LD2450.h"
#include "DoorCounter.h"
#include "ThermalCounter.h"
#include "WirelessCommunication.h"
#include "sharedVariable.h"
#include "Preferences.h"

// wifi creds are in WirelessCommunication.cpp
const bool ENABLE_WIFI = true;

#define RADAR_RX_PIN 17
#define RADAR_ALT_RX_PIN 16  // swap to this if IO17 gets nothing (TX/RX might be flipped)
#define RADAR_TX_PIN -1      // not driving the radar RX; we don't send commands
#define LED_PIN 2
#define BUTTON_PIN 0

// fusion tuning. most of these came from watching the serial log.
#define MATCH_WINDOW_MS        1000  // crossings closer than this are one group
#define RADAR_DUP_MS           550   // same direction and closer than this = double count. real pairs were 600ms+
#define MULTI_PERSON_BLOBS     3     // 3+ blobs in one frame => 2 people. one person splits into 2 at most
#define RADAR_MULTI_FRAMES     3     // logged only. a second radar target was usually a ghost, so it doesn't change the count
#define RADAR_MULTI_MIN_SEP_MM 400

// zones on both sides of the line. both trigger, then someone crosses:
// two people passed each other, even if the radar only reported one crossing.
#define ZONE_NEAR_MM           300   // just outside the 150mm deadband
#define ZONE_FAR_MM            1200
#define ZONE_APPROACH_MM_S     250   // has to be moving toward the line
#define ZONE_FRAMES            2
#define ZONE_PAIR_MARGIN_MS    1000
#define ZONE_CENTER_BEFORE_MS  300   // the crossing can start a little before the zones pair
#define ZONE_CENTER_AFTER_MS   1500

// once the radar ROI is empty, let the thermal background catch the whole frame
// (normal update ignores pixels that are already >1C off, so warm-up drift sticks)
#define DOOR_EMPTY_MS          3000
#define EMPTY_BG_ALPHA         0.05f

// only this slice across the door counts. rows, since TRAVEL_ALONG_COLS = 1.
// 0..23 is the whole frame. shrink it if people standing beside the door show up.
#define THERMAL_DOOR_MIN       0.0f
#define THERMAL_DOOR_MAX       23.0f

LD2450 radar;
DoorCounter radarCounter;
bool thermalOk = false;
bool debugStream = false;

uint32_t entries = 0, exits = 0;
volatile uint32_t occupancy = 0;  // wifi task reads this too
uint32_t ghostsRejected = 0;
uint32_t duplicatesRejected = 0;
uint32_t mergesAdded = 0;

uint32_t lastNegZoneMs = 0, lastPosZoneMs = 0;
uint8_t negZoneStreak = 0, posZoneStreak = 0;
uint32_t oppositePatternMs = 0;  // both zones fired recently; 0 if not

// last time the radar showed 2+ targets far enough apart to maybe be 2 people
uint8_t radarMultiStreak = 0;
uint32_t lastRadarMultiMs = 0;
uint8_t lastRadarMultiCount = 0;
int32_t lastRadarMultiSepMm = 0;
char lastRadarMultiPos[64] = "";
uint32_t lastRadarActivityMs = 0;

struct Crossing {
    int8_t dir;
    uint32_t ms;
    int16_t y;  // range at the crossing, mm
};

static const uint8_t kQueueLen = 8;
Crossing radarQueue[kQueueLen];
uint8_t queueLen = 0;

// one of these per thermal frame, ring buffer, so we can look back when a radar group closes
struct ThermalStat {
    uint32_t ms;
    float maxDelta;
    uint16_t maxRegion;
    uint8_t blobs;
    uint16_t areas[3];
    float heat;
    uint16_t fgArea;
};
static const uint8_t kStatLen = 64;
ThermalStat thermalStats[kStatLen];
uint8_t statHead = 0;

struct ThermalSummary {
    bool anyBlob;
    uint8_t maxBlobs;
    float peakHeat;
    uint16_t peakFgArea;
    uint16_t peakAreas[3];
    float maxDelta;
    uint16_t maxRegion;
};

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

// someone in a side zone and walking toward the line
void checkApproachZones() {
    const DoorCounter::Config& cfg = radarCounter.config();
    uint32_t now = millis();
    bool negNow = false, posNow = false;
    for (uint8_t i = 0; i < DoorCounter::kMaxTracks; i++) {
        const DoorCounter::Track& t = radarCounter.track(i);
        if (!t.active || now - t.lastSeenMs > 150) continue;
        int32_t pos = int32_t(t.x) - cfg.lineMm;
        if (pos <= -ZONE_NEAR_MM && pos >= -ZONE_FAR_MM && t.vx > ZONE_APPROACH_MM_S) negNow = true;
        if (pos >= ZONE_NEAR_MM && pos <= ZONE_FAR_MM && t.vx < -ZONE_APPROACH_MM_S) posNow = true;
    }
    negZoneStreak = negNow ? negZoneStreak + 1 : 0;
    posZoneStreak = posNow ? posZoneStreak + 1 : 0;
    if (negZoneStreak == ZONE_FRAMES) lastNegZoneMs = now;
    if (posZoneStreak == ZONE_FRAMES) lastPosZoneMs = now;

    if (lastNegZoneMs && lastPosZoneMs) {
        uint32_t gap = lastNegZoneMs > lastPosZoneMs ? lastNegZoneMs - lastPosZoneMs : lastPosZoneMs - lastNegZoneMs;
        if (gap <= ZONE_PAIR_MARGIN_MS) {
            oppositePatternMs = now;
            Serial.printf("[%8.2fs] Both approach zones triggered %lu ms apart - expecting an opposite-direction pass\n",
                          now / 1000.0f, (unsigned long)gap);
            lastNegZoneMs = lastPosZoneMs = 0;
        } else if (lastNegZoneMs < lastPosZoneMs) {
            lastNegZoneMs = 0;
        } else {
            lastPosZoneMs = 0;
        }
    }
}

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
    if (n > 0) lastRadarActivityMs = millis();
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

// entry = one long blink, exit = two short. pattern is on/off/on/... in ms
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

void countEvent(int8_t dir, const char* source) {
    if (dir > 0) {
        entries++;
        occupancy = occupancy + 1;
        startBlink(BLINK_ENTER, sizeof(BLINK_ENTER) / sizeof(BLINK_ENTER[0]));
    } else {
        exits++;
        if (occupancy > 0) occupancy = occupancy - 1;
        startBlink(BLINK_EXIT, sizeof(BLINK_EXIT) / sizeof(BLINK_EXIT[0]));
    }
    Serial.printf("[%8.2fs] %s (%s) | In: %lu  Out: %lu  Occupancy: %ld\n",
                  millis() / 1000.0f, dir > 0 ? "ENTERED" : "EXITED ", source,
                  (unsigned long)entries, (unsigned long)exits, (long)occupancy);
    if (ENABLE_WIFI) {
        update_button_count();
        update_non_vol_count();
    }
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
    // crossings arrive in time order, so the queue stays sorted
    if (queueLen == kQueueLen) resolveFusion(true);
    if (queueLen == kQueueLen) return;
    radarQueue[queueLen++] = Crossing{dir, millis(), t.y};
}

void onThermalCrossing(int8_t dir, uint8_t id) {
    if (debugStream) Serial.printf("[%8.2fs]   thermal track %u crossed %s (not counted)\n", millis() / 1000.0f, id, dir > 0 ? "IN" : "OUT");
}

// close out the queued radar crossings once it's been quiet for MATCH_WINDOW_MS
void resolveFusion(bool force) {
    if (queueLen == 0) return;
    uint32_t oldest = radarQueue[0].ms;
    uint32_t newest = radarQueue[queueLen - 1].ms;
    if (!force && millis() - newest <= MATCH_WINDOW_MS) return;

    uint8_t n = queueLen;
    queueLen = 0;

    // same direction and < RADAR_DUP_MS apart: radar saw one person twice
    uint8_t radarIn = 0, radarOut = 0, distinctIn = 0, distinctOut = 0;
    uint32_t lastIn = 0, lastOut = 0;
    char timeline[96];
    int tl = 0;
    timeline[0] = '\0';
    for (uint8_t i = 0; i < n; i++) {
        if (radarQueue[i].dir > 0) {
            if (radarIn == 0 || radarQueue[i].ms - lastIn >= RADAR_DUP_MS) distinctIn++;
            radarIn++;
            lastIn = radarQueue[i].ms;
        } else {
            if (radarOut == 0 || radarQueue[i].ms - lastOut >= RADAR_DUP_MS) distinctOut++;
            radarOut++;
            lastOut = radarQueue[i].ms;
        }
        if (tl < (int)sizeof(timeline) - 16)
            tl += snprintf(timeline + tl, sizeof(timeline) - tl, "%s%s@+%lums y=%d",
                           i ? " " : "", radarQueue[i].dir > 0 ? "IN" : "OUT",
                           (unsigned long)(radarQueue[i].ms - oldest), radarQueue[i].y);
    }

    uint32_t from = oldest - MATCH_WINDOW_MS;
    uint32_t to = newest + MATCH_WINDOW_MS;
    ThermalSummary th = summarizeThermal(from, to);

    int32_t sinceZones = (int32_t)(oldest - oppositePatternMs);
    bool opposite = oppositePatternMs != 0 &&
                    sinceZones >= -(int32_t)ZONE_CENTER_BEFORE_MS &&
                    sinceZones <= (int32_t)ZONE_CENTER_AFTER_MS;
    bool zonesExpired = oppositePatternMs != 0 &&
                        (int32_t)(newest - oppositePatternMs) > (int32_t)ZONE_CENTER_AFTER_MS;
    if (opposite || zonesExpired) oppositePatternMs = 0;

    if (!th.anyBlob) {
        ghostsRejected += radarIn + radarOut;
        Serial.printf("[%8.2fs] Radar IN %u / OUT %u ignored - no thermal blob in the door band "
                      "(thermal nearby: hottest +%.1fC, largest warm region %upx) | ghosts rejected %lu\n",
                      millis() / 1000.0f, radarIn, radarOut, th.maxDelta, th.maxRegion,
                      (unsigned long)ghostsRejected);
        return;
    }

    // heat barely changes when a second person is under the camera. blob count does.
    uint8_t people = th.maxBlobs >= MULTI_PERSON_BLOBS ? 2 : 1;
    bool radarMulti = lastRadarMultiMs != 0 &&
                      (int32_t)(lastRadarMultiMs - from) >= 0 && (int32_t)(to - lastRadarMultiMs) >= 0;
    uint8_t in = distinctIn;
    uint8_t out = distinctOut;

    if (opposite && radarIn + radarOut <= 2) {
        // passed each other. radar sometimes merges that into one crossing.
        in = out = 1;
    } else if (!opposite && people > in + out) {
        // side by side, radar only reported one of them. only fill in when every crossing went the same way.
        if (out == 0) in = people;
        else if (in == 0) out = people;
    }

    duplicatesRejected += (radarIn > in ? radarIn - in : 0) + (radarOut > out ? radarOut - out : 0);
    mergesAdded += (in > radarIn ? in - radarIn : 0) + (out > radarOut ? out - radarOut : 0);
    char radarMultiInfo[112] = "";
    if (radarMulti) snprintf(radarMultiInfo, sizeof(radarMultiInfo), ", apart by %ldmm at %s (not used)",
                             (long)lastRadarMultiSepMm, lastRadarMultiPos);
    Serial.printf("[%8.2fs] Group: radar IN %u / OUT %u [%s]%s | people: radar targets %u%s, thermal %u (%u blobs max)"
                  " -> %u | counting IN %u / OUT %u | duplicates dropped %lu, merged people added %lu"
                  " | radar jumps rejected %lu, young-track crossings ignored %lu\n",
                  millis() / 1000.0f, radarIn, radarOut, timeline, opposite ? " (opposite-direction pass: approach zones)" : "",
                  radarMulti ? lastRadarMultiCount : 1, radarMultiInfo, people, th.maxBlobs, people, in, out,
                  (unsigned long)duplicatesRejected, (unsigned long)mergesAdded,
                  (unsigned long)radarCounter.jumpsRejected(), (unsigned long)radarCounter.youngCrossingsIgnored());
    Serial.printf("           thermal: most blobs in one frame %u | at peak heat: warm area %upx, blobs [%u, %u, %u]px"
                  " | hottest +%.1fC, largest warm region %upx\n",
                  th.maxBlobs, th.peakFgArea, th.peakAreas[0], th.peakAreas[1], th.peakAreas[2],
                  th.maxDelta, th.maxRegion);

    for (uint8_t i = 0; i < in; i++) countEvent(1, "fused");
    for (uint8_t i = 0; i < out; i++) countEvent(-1, "fused");
}

void pumpRadar() {
    updateBlink();
    if (radar.update()) {
        radarCounter.update(radar);
        checkApproachZones();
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
    queueLen = 0;
    radarCounter.reset();
    reset_button_count();
    update_non_vol_count();
}

// tap = reset, hold 1-3s = debug print, hold longer = flip which side is inside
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
    init_non_vol_count();
    INIT_SHARED_VARIABLE(x, occupancy);
    if (ENABLE_WIFI) init_wifi_task();  // after x exists: the WiFi task reads it

    delay(200);
    Serial.println("Fusion door counter (MLX90640 + LD2450)");

    // sensor on the frame, looking down. X is along the walk, doorway at 0, room is +X.
    // Y is distance from the sensor. don't crank yMaxMm down without checking a wheelchair.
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

    radar.begin(Serial2, RADAR_RX_PIN, RADAR_TX_PIN);

    thermalOk = ThermalCounter::begin();
    if (thermalOk) {
        ThermalCounter::onCrossing(onThermalCrossing);
        Serial.println("MLX90640 online. Learning background - keep the doorway clear...");
    } else {
        Serial.println("MLX90640 not detected - running radar only");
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
            if (ThermalCounter::backgroundReady()) {
                recordThermalStat();
                static bool absorbing = false;
                bool empty = millis() - lastRadarActivityMs > DOOR_EMPTY_MS;
                if (empty) ThermalCounter::absorbBackground(EMPTY_BG_ALPHA);
                if (empty && !absorbing)
                    Serial.printf("[%8.2fs] Doorway empty on radar - thermal background catching up (warm area now %upx)\n",
                                  millis() / 1000.0f, ThermalCounter::maxRegion());
                absorbing = empty;
            }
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
    static int8_t radarRxPin = RADAR_RX_PIN;
    if (millis() - radar.lastFrameMs() > 2000 && millis() - lastWarn > 2000) {
        lastWarn = millis();
        if (radar.bytesReceived() == 0) {
            // nothing on this pin, try the other one
            int8_t tried = radarRxPin;
            radarRxPin = (radarRxPin == RADAR_RX_PIN) ? RADAR_ALT_RX_PIN : RADAR_RX_PIN;
            Serial2.end();
            radar.begin(Serial2, radarRxPin, RADAR_TX_PIN);
            Serial.printf("No data from LD2450 on IO%d - check 5V power and shared GND; now listening on IO%d\n",
                          tried, radarRxPin);
        } else {
            Serial.printf("LD2450 sending data (%lu bytes) but no valid frames - check baud (256000) / signal quality\n",
                          (unsigned long)radar.bytesReceived());
        }
    }
}

void init_non_vol_count()
{
  nonVol.begin("nonVolData", false);
  occupancy = 0; //nonVol.getUInt("occupancy", 0);  // not restoring across reboot right now
}

void update_non_vol_count()
{
  nonVol.putUInt("occupancy", occupancy);
}

void update_button_count()
{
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
