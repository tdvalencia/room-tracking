#ifndef LD2450_H
#define LD2450_H

#include <Arduino.h>

// HLK-LD2450. +Y is straight out from the antenna, +X is to the right.
// Positions are mm, speed is cm/s (positive = moving away).
//
// 30-byte frame, about 10 Hz:
//   AA FF 03 00 | 3 targets x 8 bytes | 55 CC
// X/Y/speed are sign-magnitude, little endian, and bit 15 set means positive
// (opposite of the usual two's complement). All zeros = empty slot.

class LD2450 {
public:
    static const uint8_t kMaxTargets = 3;
    static const uint32_t kDefaultBaud = 256000;

    struct Target {
        bool valid;
        int16_t x, y;        // mm
        int16_t speed;       // cm/s
        uint16_t resolution;
    };

    struct FirmwareVersion {
        uint16_t type;
        uint16_t major;
        uint32_t minor;
    };

void begin(HardwareSerial& serial, int8_t rxPin, int8_t txPin,
               uint32_t baud = kDefaultBaud);

    // non-blocking. true when a full frame landed since the last call.
    bool update();

    const Target& target(uint8_t i) const { return targets_[i]; }
    uint8_t targetCount() const;
    uint32_t lastFrameMs() const { return lastFrameMs_; }
    uint32_t frameCount() const { return frameCount_; }
    uint32_t badFrameCount() const { return badFrames_; }
    uint32_t bytesReceived() const { return bytesRx_; }

    // config commands. each one blocks until the ack or cmdTimeoutMs.
    bool setMultiTargetMode();
    bool setSingleTargetMode();
    bool getFirmwareVersion(FirmwareVersion& out);
    bool restart();
    bool factoryReset();

    // zone filter type: 0 off, 1 keep only inside, 2 ignore inside.
    // rectangles are two corners in mm. unused zones can be null.
    struct Zone { int16_t x1, y1, x2, y2; };
    bool setZoneFilter(uint8_t type, const Zone* zones, uint8_t count);

    void setCommandTimeout(uint32_t ms) { cmdTimeoutMs_ = ms; }

private:
    static int16_t decodeSigned(uint16_t raw);
    void parseDataFrame();
    bool feed(uint8_t b);

    bool enterConfig();
    bool exitConfig();
    bool sendCommand(uint16_t cmd, const uint8_t* value, uint8_t valueLen,
                     uint8_t* ackPayload = nullptr, uint8_t ackCap = 0,
                     uint8_t* ackLen = nullptr);
    bool runConfigCommand(uint16_t cmd, const uint8_t* value, uint8_t valueLen,
                          uint8_t* ackPayload = nullptr, uint8_t ackCap = 0,
                          uint8_t* ackLen = nullptr);

    Stream* stream_ = nullptr;
    Target targets_[kMaxTargets] = {};
    uint32_t lastFrameMs_ = 0;
    uint32_t frameCount_ = 0;
    uint32_t badFrames_ = 0;
    uint32_t bytesRx_ = 0;
    uint32_t cmdTimeoutMs_ = 300;

    // Data frame parser state
    static const uint8_t kFrameLen = 30;
    uint8_t buf_[kFrameLen];
    uint8_t idx_ = 0;
    bool newFrame_ = false;
};

#endif
