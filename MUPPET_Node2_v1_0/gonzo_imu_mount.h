#pragma once
#include <cmath>

namespace GonzoImuMount {
struct Quaternion { float w, x, y, z; };

// Permanent component-side-down BNO085, assumed flipped 180 degrees about
// the longitudinal roll axis (sensor X unchanged, Y/Z reversed).
// SH2 quaternion describes sensor attitude. Right-compose the inverse
// mounting rotation q * (0,1,0,0), equivalent to -180 degrees about X
// up to the quaternion sign. Preserve real gravity/heading; no boot zero.
// Caller has already rejected invalid/stale quaternions and validated norm2.
inline Quaternion chassis(float w, float x, float y, float z, float norm2) {
    const float inv = 1.0f / std::sqrt(norm2);
    return {-x * inv, w * inv, z * inv, -y * inv};
}
}
