#ifndef THERMAL_COUNTER_H
#define THERMAL_COUNTER_H

#include <Arduino.h>

// MLX90640 overhead detector. Same idea as thermalCamera.ino, pulled out
// so the radar sketch can call it. Crossings come back as +1 / -1.

namespace ThermalCounter {

static const uint8_t kAddress = 0x33;
static const int kCols = 32;
static const int kRows = 24;

struct Blob {
    float cx, cy;
    uint16_t area;
    float peakDelta;
    float maxTemp;
    float avgTemp;
};

static const int kMaxTracks = 8;

// positions in pixels. travel = walking direction, across = along the door width.
struct TrackInfo {
    bool visible;
    uint8_t id;
    float travel, across;
    float displacement;
};

typedef void (*CrossingCallback)(int8_t dir, uint8_t trackId);
typedef void (*IdleHook)();

bool begin();  // false if the sensor doesn't ack
void onCrossing(CrossingCallback cb);

// blocks on a full frame (~125ms). idle() runs between the two subpages
// so the radar uart can be drained.
bool update(IdleHook idle = nullptr);

bool backgroundReady();

// pull the background toward this frame. only call when the door is empty;
// the normal update won't touch pixels that are already >1C off.
void absorbBackground(float alpha);
int blobCount();
const Blob& blob(int i);
const float* frame();
TrackInfo track(int i);

// sum of (temp - background) for warm pixels in [acrossMin, acrossMax]
float heatInBand(float acrossMin, float acrossMax, uint16_t* areaOut = nullptr);

float maxDelta();
uint16_t maxRegion();

}  // namespace ThermalCounter

#endif
