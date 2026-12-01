#ifndef THERMAL_COUNTER_H
#define THERMAL_COUNTER_H

#include <Arduino.h>

// MLX90640 overhead people detector (same pipeline and tuning as
// thermalCamera/thermalCamera.ino), packaged so it can run next to the radar.
//
// Per frame: background subtraction -> 3x3 smoothing -> threshold ->
// connected regions -> peak split -> size filter -> tracking -> center-line
// crossing. Each crossing is reported through the callback with +1 (IN) or
// -1 (OUT) according to the thermal camera's own sense of direction.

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

// A thermal track as seen in the latest frame. Positions are in pixels;
// `travel` is along the walking direction, `across` is along the door width.
struct TrackInfo {
    bool visible;          // active and matched to a blob this frame
    uint8_t id;
    float travel, across;
    float displacement;    // travel distance since the track started (signed)
};

typedef void (*CrossingCallback)(int8_t dir, uint8_t trackId);
typedef void (*IdleHook)();

// Returns false if the sensor does not answer on I2C.
bool begin();
void onCrossing(CrossingCallback cb);

// Blocks until a full frame (both subpages) is read, ~125 ms at the configured
// refresh rate. `idle` is called between subpage reads so other sensors can be
// serviced. Returns true when a frame was processed.
bool update(IdleHook idle = nullptr);

bool backgroundReady();
int blobCount();
const Blob& blob(int i);
const float* frame();   // 32x24 temperatures, row-major
TrackInfo track(int i); // i in [0, kMaxTracks)

// Sum of (temperature - background) over foreground pixels whose position across
// the door width is in [acrossMin, acrossMax]. Grows with the number of people
// in view regardless of how their blobs split or merge. `areaOut` (optional)
// receives the number of those pixels.
float heatInBand(float acrossMin, float acrossMax, uint16_t* areaOut = nullptr);

// Diagnostics for the last processed frame, before any blob filtering:
// hottest smoothed pixel above background (°C) and largest warm region (px).
float maxDelta();
uint16_t maxRegion();

}  // namespace ThermalCounter

#endif
