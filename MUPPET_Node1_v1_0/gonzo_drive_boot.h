#pragma once
#include <stdint.h>

namespace GonzoBoot {
// Legacy MKS/0.5.x startup states only: never closed-loop, homing or unknown.
constexpr bool calibration(uint8_t state) {
    return state == 2 || state == 3 || state == 4 || state == 6 || state == 7;
}
enum class Phase : uint8_t { Quiet=0, Readiness=1, Verify=2, Normal=3 };
enum class Reason : uint8_t {
    None=0, UnexpectedState=1, CalibrationError=2, MissingHeartbeat=3,
    DriveError=4, CalibrationTimeout=5, ReadinessLost=6, EncoderTimeout=7,
    Bumper=8, Tilt=9, Estop=10
};
constexpr uint16_t diagCanId = 0x105; // reserved additive Node 1 fault snapshot
struct Diagnostic {
    Reason reason=Reason::None;
    Phase phase=Phase::Quiet;
    uint8_t axis=0xff, state=0xff;
    uint32_t errors=0;
    void record(Reason why, Phase at, uint8_t which=0xff, uint8_t observed=0xff, uint32_t err=0) {
        if (reason != Reason::None) return; // retain first observation until explicit reset
        reason=why; phase=at; axis=which; state=observed; errors=err;
    }
    void pack(uint8_t (&b)[8]) const {
        b[0]=0x10 | uint8_t(phase); b[1]=uint8_t(reason); b[2]=axis; b[3]=state;
        for (unsigned i=0;i<4;++i) b[4+i]=uint8_t(errors>>(8*i));
    }
};
struct Startup {
    static constexpr uint32_t quietMs = 15000;
    static constexpr uint32_t readinessMs = 30000; // total from CAN initialization
    static constexpr uint32_t verifyMs = 1500;
    uint32_t start=0, verifyAt=0;
    bool quietDone=false, verifying=false, finished=false;
    void begin(uint32_t now) { *this=Startup{}; start=now; }
    bool elapsed(uint32_t now) const { return quietDone || now-start >= quietMs; }
    void tick(uint32_t now) { if (elapsed(now)) quietDone=true; }
    bool readinessExpired(uint32_t now) const { return now-start >= readinessMs; }
    bool postQuiet(uint32_t stamp) const { return stamp-start >= quietMs; }
    Phase phase(uint32_t now, bool boot) const {
        return !boot ? Phase::Normal : verifying ? Phase::Verify :
            elapsed(now) ? Phase::Readiness : Phase::Quiet;
    }
    // Classify calibration by state/phase, NOT by age of cached heartbeat.
    // Deadline enforcement belongs to serviceStartup; calibration errors are
    // latched separately and stop immediately, never treated as authorized.
    bool passiveCalibration(bool inBoot, uint8_t state) const {
        return inBoot && !finished && !verifying && calibration(state);
    }
    void startVerify(uint32_t now) { verifying=true; verifyAt=now; }
    bool expired(uint32_t now) const { return verifying && now-verifyAt >= verifyMs; }
    void finish() { finished=true; }
};
}
