#pragma once
#include <stdint.h>

namespace GonzoPoll {
// At most one RTR per service call, no catch-up burst. Millis wrap safe.
// A late call shifts the schedule rather than crowding the next request.
struct Schedule {
    static constexpr uint32_t spacingMs = 25;
    uint32_t last = 0;
    bool started = false;
    uint8_t next = 0;
    int take(uint32_t now) {
        if (started && now - last < spacingMs) return -1;
        started = true;
        last = now;
        uint8_t axis = next;
        next ^= 1;
        return axis;
    }
};
// 0x102 mask additions. Axis slot 0=port, slot 1=starboard.
// No impact on motion authorization, and never clear on a good TX.
constexpr uint8_t velocityFault(unsigned slot) { return uint8_t(0x04u << slot); }
constexpr uint8_t encoderFault(unsigned slot) { return uint8_t(0x10u << slot); }
constexpr uint8_t txMask = 0x3c;
}
