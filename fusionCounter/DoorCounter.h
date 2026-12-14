#ifndef DOOR_COUNTER_H
#define DOOR_COUNTER_H

#include <Arduino.h>
#include "LD2450.h"

// Doorway line on the LD2450 frame.
// The radar's target slots swap around, so we keep our own tracks and
// match detections to wherever we expect the track to be (last X + velocity).
// A track has to sit on the new side of the line for confirmFrames before it counts.
// Really fast line crossings and brand-new tracks are ignored (radar jumps).
class DoorCounter {
public:
    enum Axis : uint8_t { AXIS_X, AXIS_Y };
    enum Event : int8_t { EXITED = -1, NONE = 0, ENTERED = 1 };

    struct Config {
        Axis axis = AXIS_X;
        int16_t lineMm = 0;
        int16_t hysteresisMm = 200;
        bool insideIsPositive = true;

        int16_t xMinMm = -3000, xMaxMm = 3000;
        int16_t yMinMm = 1000,  yMaxMm = 6000;

        uint8_t confirmFrames = 2;
        uint32_t trackTimeoutMs = 1000;
        uint16_t gateMm = 500;
        uint16_t maxSpeedMmPerS = 3000;       // gate grows while a track is missing
        uint16_t maxCrossSpeedMmPerS = 3500;  // faster than this across the line = jump, not a person
        uint8_t minHitsToCount = 4;
    };

    struct Track {
        bool active;
        uint8_t id;
        int16_t x, y;
        float vx;  // mm/s along X, smoothed
        int8_t side;  // -1 outside, +1 inside, 0 unknown
        int8_t pendingSide;
        uint8_t pendingCount;
        uint8_t hits;
        uint32_t lastSeenMs;
    };

    typedef void (*EventCallback)(Event ev, const Track& track, const DoorCounter& counter);

    static const uint8_t kMaxTracks = 6;

    DoorCounter() {}
    explicit DoorCounter(const Config& cfg) : cfg_(cfg) {}

    void setConfig(const Config& cfg) { cfg_ = cfg; }
    const Config& config() const { return cfg_; }
    void onEvent(EventCallback cb) { cb_ = cb; }

    // once per new radar frame. return is entries minus exits this frame.
    int8_t update(const LD2450& radar, uint32_t nowMs = millis());

    uint32_t entries() const { return entries_; }
    uint32_t exits() const { return exits_; }
    int32_t occupancy() const { return occupancy_; }
    void setOccupancy(int32_t n) { occupancy_ = n < 0 ? 0 : n; }
    void reset();

    const Track& track(uint8_t i) const { return tracks_[i]; }

    uint32_t jumpsRejected() const { return jumpsRejected_; }
    uint32_t youngCrossingsIgnored() const { return youngCrossingsIgnored_; }

private:
    int8_t sideOf(int16_t x, int16_t y) const;
    bool inRoi(int16_t x, int16_t y) const;
    Event stepSide(Track& t);

    Config cfg_;
    Track tracks_[kMaxTracks] = {};
    EventCallback cb_ = nullptr;
    uint8_t nextId_ = 1;
    uint32_t entries_ = 0;
    uint32_t exits_ = 0;
    int32_t occupancy_ = 0;
    uint32_t jumpsRejected_ = 0;
    uint32_t youngCrossingsIgnored_ = 0;
};

#endif
