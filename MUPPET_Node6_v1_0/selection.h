#pragma once
#include <cstdint>
#include "muppet_types.h"

struct Selection {
    enum Phase { Idle, Waiting, Selected, Requested, Unconfirmed, Expired };
    Phase phase = Idle;
    uint32_t sent = 0;
    void update(uint32_t now, bool standby) {
        if (!standby) phase = Idle;
        else if (phase == Requested && now-sent >= 2000) phase = Unconfirmed;
        else if ((phase == Waiting && now-sent >= 1500) ||
                 (phase == Selected && now-sent >= 15000)) phase = Expired;
    }
    bool select(uint32_t now, bool standby) {
        update(now,standby);
        if (!standby || (phase!=Idle && phase!=Expired && phase!=Unconfirmed)) return false;
        phase=Waiting;
        sent=now;
        return true;
    }
    void ack(uint32_t now, bool standby, uint8_t id) {
        update(now,standby);
        if (phase==Waiting && id==MISSION_TEST) phase=Selected;
    }
    bool start(uint32_t now, bool standby) {
        update(now,standby);
        if (phase!=Selected) return false;
        phase=Requested;
        sent=now;
        return true;
    }
};
