#pragma once
#include <stdint.h>

// Stops on unexpected non-IDLE heartbeat, not a replacement for hard power cut.
// A new observation is necessary for another attempt; no busy-loop CAN writes.
namespace GonzoDriveGuard {
struct Guard {
    bool latched = false, pending = false, attempted = false;
    uint32_t lastAttempt = 0;
    void observe(bool authorized, bool confirmingStop, uint8_t state, uint8_t idle) {
        if (authorized || confirmingStop || state == idle) return;
        latched = pending = true;
    }
    bool due(uint32_t now) const {
        return pending && (!attempted || now-lastAttempt >= 250);
    }
    void didAttempt(uint32_t now) {
        pending = false;
        attempted = true;
        lastAttempt = now;
    }
    bool clear(bool freshCleanIdle) {
        if (!freshCleanIdle || pending) return false;
        *this = Guard{};
        return true;
    }
};
}
