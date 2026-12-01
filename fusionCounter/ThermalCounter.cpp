#include "ThermalCounter.h"

#include <Wire.h>
#include "MLX90640_API.h"
#include "MLX9064X_I2C_Driver.h"

#define TA_SHIFT 8

#define COLS ThermalCounter::kCols
#define ROWS ThermalCounter::kRows
#define NPIX (COLS * ROWS)

// ---------------- Background model ----------------
#define BG_INIT_FRAMES   40     // Frames averaged at startup (keep doorway EMPTY)
#define BG_ALPHA         0.01f  // Background adaptation rate (per frame)
#define BG_UPDATE_DELTA  1.0f   // Only pixels this close to background get updated

// ---------------- Detection tuning ----------------
#define FG_DELTA         1.0f   // °C above background to count as foreground (hair-covered heads read only ~+1-2)
#define PEAK_MIN_DELTA   1.5f   // A blob must have a peak at least this far above background
#define PEAK_RADIUS      12      // Min spacing between heads (px). Raise if one person splits in two.
#define MIN_BLOB_AREA    60     // px
#define MAX_BLOB_AREA    NPIX   // px; a person directly underneath can fill nearly the whole frame
#define MAX_BLOBS        12
#define SMOOTH_DELTA     1      // 1 = 3x3 average of the difference image

// ---------------- Tracking / counting ----------------
#define MAX_TRACKS       ThermalCounter::kMaxTracks
#define MATCH_DIST       7.0f   // Max px a person can move between frames and stay the same track (~8 fps)
#define MAX_MISSED       4      // Frames a track may vanish before being dropped
#define TRAVEL_ALONG_COLS 1     // 1 = people walk along the 32-px axis, 0 = along the 24-px axis
#define LINE_HYSTERESIS  1.0f   // Dead zone (px) either side of the center line
#define SWAP_DIRECTION   0      // 1 = flip which direction counts as IN

namespace ThermalCounter {

namespace {

struct BlobWork {
    uint8_t comp;
    uint16_t idx;
    uint16_t area;
    float sumW, sumX, sumY, sumT;
    float peakDelta;
    float maxTemp;
};

struct Track {
    bool active;
    uint8_t id;
    float x, y;
    float startTravel;
    int8_t side;
    uint8_t missed;
};

float temps[NPIX];
float bg[NPIX];
float sd[NPIX];
uint8_t fg[NPIX];
uint8_t comp[NPIX];
uint16_t stackBuf[NPIX];
paramsMLX90640 params;

BlobWork work[MAX_BLOBS];
Blob blobs[MAX_BLOBS];
int nBlobs = 0;
Track tracks[MAX_TRACKS];
uint8_t nextTrackId = 1;
uint16_t bgFrames = 0;
CrossingCallback crossingCb = nullptr;
float frameMaxDelta = 0;
uint16_t frameMaxRegion = 0;

void computeDelta() {
    static float raw[NPIX];
    for (int i = 0; i < NPIX; i++) raw[i] = temps[i] - bg[i];

#if SMOOTH_DELTA
    for (int r = 0; r < ROWS; r++) {
        for (int c = 0; c < COLS; c++) {
            float sum = 0; int n = 0;
            for (int dr = -1; dr <= 1; dr++) {
                int rr = r + dr;
                if (rr < 0 || rr >= ROWS) continue;
                for (int dc = -1; dc <= 1; dc++) {
                    int cc = c + dc;
                    if (cc < 0 || cc >= COLS) continue;
                    sum += raw[rr * COLS + cc];
                    n++;
                }
            }
            sd[r * COLS + c] = sum / n;
        }
    }
#else
    memcpy(sd, raw, sizeof(sd));
#endif
}

// Slowly absorb the environment into the background, but never absorb people
void updateBackground() {
    for (int i = 0; i < NPIX; i++) {
        if (sd[i] < BG_UPDATE_DELTA) bg[i] += BG_ALPHA * (temps[i] - bg[i]);
    }
}

int detectBlobs() {
    frameMaxDelta = sd[0];
    for (int i = 0; i < NPIX; i++) {
        fg[i] = (sd[i] >= FG_DELTA) ? 1 : 0;
        if (sd[i] > frameMaxDelta) frameMaxDelta = sd[i];
    }

    // Connected components (8-connectivity)
    memset(comp, 0, sizeof(comp));
    uint8_t nComp = 0;
    frameMaxRegion = 0;
    for (int start = 0; start < NPIX; start++) {
        if (!fg[start] || comp[start]) continue;
        if (nComp == 255) break;
        nComp++;

        int sp = 0;
        uint16_t regionSize = 0;
        stackBuf[sp++] = start;
        comp[start] = nComp;
        while (sp > 0) {
            int idx = stackBuf[--sp];
            regionSize++;
            int r = idx / COLS, c = idx % COLS;
            for (int dr = -1; dr <= 1; dr++) {
                for (int dc = -1; dc <= 1; dc++) {
                    if (dr == 0 && dc == 0) continue;
                    int nr = r + dr, nc = c + dc;
                    if (nr < 0 || nr >= ROWS || nc < 0 || nc >= COLS) continue;
                    int n = nr * COLS + nc;
                    if (!fg[n] || comp[n]) continue;
                    comp[n] = nComp;
                    stackBuf[sp++] = n;
                }
            }
        }
        if (regionSize > frameMaxRegion) frameMaxRegion = regionSize;
    }

    // Heat peaks (one per head) inside each component
    int nPeaks = 0;
    memset(work, 0, sizeof(work));
    for (int r = 0; r < ROWS && nPeaks < MAX_BLOBS; r++) {
        for (int c = 0; c < COLS && nPeaks < MAX_BLOBS; c++) {
            int i = r * COLS + c;
            if (!fg[i] || sd[i] < PEAK_MIN_DELTA) continue;

            bool isPeak = true;
            for (int dr = -PEAK_RADIUS; dr <= PEAK_RADIUS && isPeak; dr++) {
                int nr = r + dr;
                if (nr < 0 || nr >= ROWS) continue;
                for (int dc = -PEAK_RADIUS; dc <= PEAK_RADIUS; dc++) {
                    int nc = c + dc;
                    if (nc < 0 || nc >= COLS) continue;
                    int n = nr * COLS + nc;
                    if (n == i || comp[n] != comp[i]) continue;
                    if (sd[n] > sd[i] || (sd[n] == sd[i] && n < i)) { isPeak = false; break; }
                }
            }
            if (isPeak) {
                BlobWork& b = work[nPeaks++];
                b.comp = comp[i];
                b.idx = i;
                b.peakDelta = sd[i];
                b.maxTemp = -1000.0f;
            }
        }
    }

    // Assign every foreground pixel to its nearest peak in the same component
    for (int i = 0; i < NPIX; i++) {
        if (!fg[i]) continue;
        int r = i / COLS, c = i % COLS;
        int best = -1, bestD2 = 0x7FFF;
        for (int p = 0; p < nPeaks; p++) {
            if (work[p].comp != comp[i]) continue;
            int pr = work[p].idx / COLS, pc = work[p].idx % COLS;
            int d2 = (r - pr) * (r - pr) + (c - pc) * (c - pc);
            if (d2 < bestD2) { bestD2 = d2; best = p; }
        }
        if (best < 0) continue;

        BlobWork& b = work[best];
        float w = sd[i];
        b.area++;
        b.sumW += w;
        b.sumX += w * c;
        b.sumY += w * r;
        b.sumT += temps[i];
        if (temps[i] > b.maxTemp) b.maxTemp = temps[i];
    }

    // Size filter + finalize
    int count = 0;
    for (int p = 0; p < nPeaks; p++) {
        const BlobWork& w = work[p];
        if (w.area < MIN_BLOB_AREA || w.area > MAX_BLOB_AREA || w.sumW <= 0) continue;
        Blob& b = blobs[count++];
        b.cx = w.sumX / w.sumW;
        b.cy = w.sumY / w.sumW;
        b.area = w.area;
        b.peakDelta = w.peakDelta;
        b.maxTemp = w.maxTemp;
        b.avgTemp = w.sumT / w.area;
    }
    return count;
}

inline float travelCoord(float x, float y) {
#if TRAVEL_ALONG_COLS
    (void)y; return x;
#else
    (void)x; return y;
#endif
}

inline float lineCenter() {
#if TRAVEL_ALONG_COLS
    return (COLS - 1) / 2.0f;
#else
    return (ROWS - 1) / 2.0f;
#endif
}

int8_t zoneOf(float pos, int8_t previous) {
    float line = lineCenter();
    if (pos < line - LINE_HYSTERESIS) return -1;
    if (pos > line + LINE_HYSTERESIS) return +1;
    return previous;
}

void registerCrossing(int8_t from, int8_t to, uint8_t id) {
    bool isIn = (from < 0 && to > 0);
#if SWAP_DIRECTION
    isIn = !isIn;
#endif
    if (crossingCb) crossingCb(isIn ? 1 : -1, id);
}

void updateTracks() {
    bool claimed[MAX_TRACKS] = {false};

    for (int b = 0; b < nBlobs; b++) {
        int best = -1;
        float bestD2 = MATCH_DIST * MATCH_DIST;
        for (int t = 0; t < MAX_TRACKS; t++) {
            if (!tracks[t].active || claimed[t]) continue;
            float dx = blobs[b].cx - tracks[t].x;
            float dy = blobs[b].cy - tracks[t].y;
            float d2 = dx * dx + dy * dy;
            if (d2 < bestD2) { bestD2 = d2; best = t; }
        }

        if (best >= 0) {
            Track& tr = tracks[best];
            tr.x = blobs[b].cx;
            tr.y = blobs[b].cy;
            tr.missed = 0;
            claimed[best] = true;

            int8_t zone = zoneOf(travelCoord(tr.x, tr.y), tr.side);
            if (tr.side != 0 && zone != 0 && zone != tr.side) registerCrossing(tr.side, zone, tr.id);
            tr.side = zone;
        } else {
            for (int t = 0; t < MAX_TRACKS; t++) {
                if (tracks[t].active) continue;
                tracks[t].active = true;
                tracks[t].id = nextTrackId++;
                if (nextTrackId == 0) nextTrackId = 1;
                tracks[t].x = blobs[b].cx;
                tracks[t].y = blobs[b].cy;
                tracks[t].missed = 0;
                tracks[t].startTravel = travelCoord(tracks[t].x, tracks[t].y);
                tracks[t].side = zoneOf(tracks[t].startTravel, 0);
                claimed[t] = true;
                break;
            }
        }
    }

    for (int t = 0; t < MAX_TRACKS; t++) {
        if (!tracks[t].active || claimed[t]) continue;
        if (++tracks[t].missed > MAX_MISSED) tracks[t].active = false;
    }
}

}  // namespace

bool begin() {
    Wire.begin();
    Wire.setClock(1000000);

    Wire.beginTransmission(kAddress);
    if (Wire.endTransmission() != 0) return false;

    static uint16_t ee[832];
    if (MLX90640_DumpEE(kAddress, ee) != 0) Serial.println("MLX90640: failed to load system parameters");
    if (MLX90640_ExtractParameters(ee, &params) != 0) Serial.println("MLX90640: parameter extraction failed");

    // 0x04 = 8Hz, 0x05 = 16Hz (per subpage)
    MLX90640_SetRefreshRate(kAddress, 0x05);

    memset(tracks, 0, sizeof(tracks));
    bgFrames = 0;
    return true;
}

void onCrossing(CrossingCallback cb) { crossingCb = cb; }

bool update(IdleHook idle) {
    int okSubpages = 0;
    for (int s = 0; s < 2; s++) {
        uint16_t frameData[834];
        int status = MLX90640_GetFrameData(kAddress, frameData);
        if (idle) idle();
        if (status < 0) continue;

        float ta = MLX90640_GetTa(frameData, &params);
        MLX90640_CalculateTo(frameData, &params, 0.95f, ta - TA_SHIFT, temps);
        okSubpages++;
    }
    if (okSubpages < 2) return false;

    for (int i = 0; i < NPIX; i++) {
        if (isnan(temps[i])) temps[i] = (bgFrames > 0) ? bg[i] : 25.0f;
    }

    if (bgFrames < BG_INIT_FRAMES) {
        for (int i = 0; i < NPIX; i++) {
            if (bgFrames == 0) bg[i] = temps[i];
            else bg[i] += (temps[i] - bg[i]) / (float)(bgFrames + 1);
        }
        bgFrames++;
        nBlobs = 0;
        return true;
    }

    computeDelta();
    nBlobs = detectBlobs();
    updateTracks();
    updateBackground();
    return true;
}

bool backgroundReady() { return bgFrames >= BG_INIT_FRAMES; }
int blobCount() { return nBlobs; }
const Blob& blob(int i) { return blobs[i]; }
const float* frame() { return temps; }
TrackInfo track(int i) {
    const Track& t = tracks[i];
    TrackInfo info = {false, 0, 0, 0, 0};
    if (!t.active || t.missed > 0) return info;
    info.visible = true;
    info.id = t.id;
    float travel = travelCoord(t.x, t.y);
    info.travel = travel;
#if TRAVEL_ALONG_COLS
    info.across = t.y;
#else
    info.across = t.x;
#endif
    info.displacement = travel - t.startTravel;
    return info;
}

float heatInBand(float acrossMin, float acrossMax, uint16_t* areaOut) {
    float heat = 0;
    uint16_t area = 0;
    for (int i = 0; i < NPIX; i++) {
        if (!fg[i]) continue;
#if TRAVEL_ALONG_COLS
        float across = i / COLS;
#else
        float across = i % COLS;
#endif
        if (across >= acrossMin && across <= acrossMax) {
            heat += sd[i];
            area++;
        }
    }
    if (areaOut) *areaOut = area;
    return heat;
}

float maxDelta() { return frameMaxDelta; }
uint16_t maxRegion() { return frameMaxRegion; }

}  // namespace ThermalCounter
