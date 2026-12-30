#pragma once
#include <cmath>
#include <cstring>
#include <cstdint>
#include "muppet_can_ids.h"

constexpr uint16_t leftVI = (1<<5)|0x17, rightVI = (2<<5)|0x17;
struct PanelHealth {
    int tenths = -1;
    uint32_t sampleMs = 0;

    void expire(uint32_t now) {
        if (now - sampleMs >= 3000) tenths = -1;
    }
    void sample(uint16_t id, const uint8_t *data, uint8_t len, uint32_t now) {
        if (!((id == CAN_POWER_VBAT && len == 4) ||
              ((id == leftVI || id == rightVI) && len == 8))) return;
        float volts;
        static_assert(sizeof(volts)==4);
        std::memcpy(&volts,data,4);
        if (!std::isfinite(volts) || volts < 0 || volts > 60) return;
        tenths = int(volts * 10 + 0.5f);
        sampleMs = now;
    }
    bool reply(uint16_t id, const uint8_t *data, uint8_t len, bool modeFresh, uint8_t *out) const {
        if (id != CAN_NODE_QUERY || len != 2 || data[0] != 6) return false;
        out[0] = 6;
        out[1] = data[1];
        out[3] = 7;
        out[4] = 1 | (modeFresh ? 2 : 0) | (tenths >= 0 ? 4 : 0);
        out[2] = out[4] == out[3] ? 1 : 2;
        out[5] = 1;
        return true;
    }
};
