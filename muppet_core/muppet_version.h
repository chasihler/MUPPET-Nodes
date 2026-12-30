#pragma once
#include <stdint.h>
#include "muppet_can_ids.h"

// Zero is reserved for local builds outside the release workflow.
#ifndef MUPPET_FW_CODE
#define MUPPET_FW_CODE 0
#endif
namespace MuppetVersion {
constexpr uint16_t pack(unsigned series, unsigned major, unsigned build) {
    return (series << 12) | (major << 8) | build;
}
static_assert(MUPPET_FW_CODE >= 0 && MUPPET_FW_CODE <= 65535, "Invalid firmware code");
constexpr uint16_t code = MUPPET_FW_CODE;
constexpr bool newer(uint16_t remote, uint16_t threshold) {
    return remote != 0 && remote > threshold;
}
inline void encode(uint8_t* out) {
    out[6] = code >> 8;
    out[7] = code & 255;
}
inline bool respond(uint8_t node, const uint8_t* req, unsigned len, uint8_t* out) {
    if (len != 2 || req[0] != node) return false;
    out[0]=node;
    out[1]=req[1];
    // Only liveness established. No sensor or drive readiness claim.
    out[2]=0;
    out[3]=out[4]=0;
    out[5]=1;
    encode(out);
    return true;
}
}
