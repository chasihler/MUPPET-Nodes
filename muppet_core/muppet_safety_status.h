#pragma once
#include <stdint.h>
#include <stddef.h>
#include "muppet_types.h"

// CAN_SYSTEM_FAULTS (0x102), v1 periodic snapshot. Legacy byte 0 is unchanged.
namespace SafetyStatus {
constexpr uint8_t Version = 1;
constexpr uint8_t Bumper = 1, ImuUnavailable = 2, TiltUnsafe = 4,
                  TiltLatched = 8, PriorFault = 16;
constexpr uint8_t Blockers = Bumper | ImuUnavailable | TiltUnsafe;
constexpr uint8_t KnownFlags = Blockers | TiltLatched | PriorFault;
constexpr int16_t InvalidAngle = 32767;
constexpr uint32_t ExpiryMs = 1500;

inline void pack(uint8_t* out, uint8_t faultMask, RobotMode mode, uint8_t flags,
                 int16_t roll10, int16_t pitch10) {
    out[0]=faultMask; out[1]=Version; out[2]=uint8_t(mode); out[3]=flags;
    if (flags & ImuUnavailable) roll10=pitch10=InvalidAngle;
    out[4]=uint8_t(roll10); out[5]=uint8_t(uint16_t(roll10)>>8);
    out[6]=uint8_t(pitch10); out[7]=uint8_t(uint16_t(pitch10)>>8);
}

struct Sample {
    bool seen=false;
    uint8_t faults=0, flags=0;
    RobotMode mode=RobotMode::BOOT;
    int16_t roll10=InvalidAngle, pitch10=InvalidAngle;
    uint32_t stamp=0;

    bool decode(const uint8_t* d, size_t len, uint32_t now) {
        if (len!=8 || d[1]!=Version || d[2]>uint8_t(RobotMode::RC_SELECTED) ||
            (d[3] & ~KnownFlags)) return false;
        const int16_t r=int16_t(uint16_t(d[4]) | uint16_t(d[5])<<8),
                      p=int16_t(uint16_t(d[6]) | uint16_t(d[7])<<8);
        if (d[3]&ImuUnavailable) {
            if (r!=InvalidAngle || p!=InvalidAngle || (d[3]&TiltUnsafe)) return false;
        } else if (r < -1800 || r > 1800 || p < -1800 || p > 1800) return false;
        faults=d[0]; mode=RobotMode(d[2]); flags=d[3];
        roll10=r; pitch10=p; stamp=now; seen=true; return true;
    }

    bool fresh(uint32_t now, RobotMode current) const {
        return seen && mode==current && now-stamp<ExpiryMs;
    }
};
} // namespace SafetyStatus
