#pragma once
#include <stdint.h>
namespace GonzoRangeHealth {
// SCENE_NO_RETURN means weak/no reliable reflection, not proof of clear space.
// Keep the legacy distance invalid and distinguish hardware/IO failures.
enum Quality : uint8_t { Measured=0, BeyondRange=1, OtherInvalid=2, Fault=3 };
inline Quality classify(bool ioOK, uint8_t status, uint16_t mm) {
    if (!ioOK || status == 5 || status == 8 || status == 10 || status == 255) return Fault;
    if (status == 0 && mm > 0 && mm != 0xffff) return Measured;
    if (status == 2 || status == 12) return BeyondRange;
    return OtherInvalid;
}
inline bool healthy(Quality q) { return q == Measured || q == BeyondRange; }
}
