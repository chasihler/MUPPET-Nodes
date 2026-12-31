#pragma once
#include <cmath>
#include <stdint.h>

// Encoder positions and velocities are forward-positive on both wheels.
namespace GonzoStandTurn {
constexpr float speed = 0.30f; // 18 RPM; verified usable in independent motor tests
constexpr uint32_t rampMs = 600; // bounded startup ramp, not a sustained creep
// Start zero-target stop early enough to leave nominal position margin.
// Verify actual braking/settling in integrated testing; no automatic coast.
constexpr float target = 1.0f, stopAt = 0.96f;
constexpr float tolerance = 0.05f;
constexpr uint32_t timeoutMs = 30000, holdMs = 2000;
constexpr float overspeed = 0.50f; // 30 RPM measured; command cap remains 18 RPM
constexpr uint32_t overspeedRecoverMs = 2000;
enum Result { Running, Complete, Invalid, Timeout, Overshoot, Rollback, OverspeedTimeout };
struct Test {
    float startL = 0, startR = 0;
    uint32_t started = 0, rampAt = 0, settled = 0, sampleL = 0, sampleR = 0;
    bool holding = false, reachedL = false, reachedR = false, odometerWarning = false;
    bool speedRecoveryActive = false;
    uint32_t speedRecoverySince = 0, speedSampleL = 0, speedSampleR = 0;
    uint8_t speedRecoveryMask = 0;
    void begin(uint32_t now, float l, float r) {
        *this = Test{};
        startL = l; startR = r; started = rampAt = now;
    }
    void resumeRamp(uint32_t now) { rampAt=now; }
    bool speedRecoveryExpired(uint32_t now) const {
        return speedRecoveryActive && now-speedRecoverySince>=overspeedRecoverMs;
    }
    static float command(float progress, uint32_t elapsed) {
        if (progress >= stopAt) return 0;
        // Avoid sustained low-speed approach: Hall feedback is coarse and
        // bench tests showed 6/12 RPM jerky. A reached wheel is latched
        // to zero; other inhibits can still command zero at any point.
        const float ramp = speed * float(elapsed) / float(rampMs);
        return std::fmin(speed, ramp);
    }
    Result tick(uint32_t now, float l, float r, float vl, float vr,
                uint32_t stampL, uint32_t stampR, float &outL, float &outR, bool zeroOnly=false) {
        outL = outR = 0;
        const float a = l-startL, b = r-startR;
        if (!std::isfinite(a) || !std::isfinite(b) ||
            !std::isfinite(vl) || !std::isfinite(vr) ||
            now-stampL > 200 || now-stampR > 200) return Invalid;
        if (now-started >= timeoutMs) return Timeout;
        if (a < -tolerance || b < -tolerance || a > target+tolerance ||
            b > target+tolerance)
            return Overshoot; // positional overshoot/reverse is never graced
        odometerWarning = std::fabs(a-b)>0.15f;
        reachedL |= a >= stopAt;
        reachedR |= b >= stopAt;
        if ((reachedL && a < target-tolerance) || (reachedR && b < target-tolerance))
            return Rollback;
        // Separate an encoder speed excursion from a positional fault. Keep
        // closed loop with paired zero targets while waiting for the drive
        // controllers to settle (no IDLE until abort). Never extend a window
        // with repeated high samples, and require new feedback from both.
        const uint8_t fast=(std::fabs(vl)>overspeed?1:0)|(std::fabs(vr)>overspeed?2:0);
        if (!speedRecoveryActive && fast) {
            speedRecoveryActive=true;
            speedRecoverySince=now;
            speedSampleL=stampL; speedSampleR=stampR;
            speedRecoveryMask=fast;
        }
        if (speedRecoveryActive) {
            speedRecoveryMask |= fast;
            holding=false; // do not count excursion time toward final stationary settle
            if (speedRecoveryExpired(now)) return OverspeedTimeout;
            if (!fast && std::fabs(vl)<=speed && std::fabs(vr)<=speed &&
                stampL!=speedSampleL && stampR!=speedSampleR) {
                speedRecoveryActive=false;
                resumeRamp(now);
            }
            return Running; // paired zero on entry, throughout, and on recovery tick
        }
        if (zeroOnly) { holding=false; return Running; }
        if (reachedL && reachedR) {
            if (std::fabs(vl)>0.02f || std::fabs(vr)>0.02f) {
                holding = false;
                return Running;
            }
            if (!holding) {
                holding=true; settled=now; sampleL=stampL; sampleR=stampR;
            }
            if (now-settled >= holdMs && stampL != sampleL && stampR != sampleR)
                return Complete;
            return Running;
        }
        // Once settling starts, never restart motion after a rollback.
        if (holding) return Rollback;
        outL=reachedL ? 0 : command(a, now-rampAt);
        outR=reachedR ? 0 : command(b, now-rampAt);
        return Running;
    }
};
}
