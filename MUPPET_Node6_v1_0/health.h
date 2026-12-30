#pragma once
#include <cmath>
#include <cstring>
#include <cstdint>
#include "muppet_version.h"

#ifndef MUPPET_ROBOT_GONZO
#define MUPPET_ROBOT_GONZO
#endif
#include "robots_def.h"
static_assert(!GONZO_ODRIVE_EXTENDED, "Panel requires standard CANSimple frames");
struct PanelHealth {
    int tenths = -1;
    uint32_t sampleMs = 0;
    bool direct = false;

    uint32_t voltageColor(uint32_t now, uint32_t normal) const {
        if (tenths < 0 || tenths > GonzoDrive::warningDecivolts) return normal;
        if (tenths > GonzoDrive::criticalDecivolts) return 0xFFFF00;
        return (now / 500u) % 2 ? 0x990000 : 0xFF3030;
    }

    void expire(uint32_t now) {
        if (now - sampleMs >= GonzoDrive::voltageExpiryMs) tenths = -1;
    }
    void sample(uint16_t id, const uint8_t *data, uint8_t len, uint32_t now) {
        if (!((id == CAN_POWER_VBAT && len == 4) ||
              (id == GonzoDrive::voltageId && len == 8))) return;
        if (id == CAN_POWER_VBAT && direct && now - sampleMs < GonzoDrive::voltageExpiryMs) return;
        float volts;
        static_assert(sizeof(volts)==4);
        std::memcpy(&volts,data,4);
        if (!std::isfinite(volts) || volts < 0 || volts > 60) return;
        tenths = int(volts * 10 + 0.5f);
        direct = id == GonzoDrive::voltageId;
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
        MuppetVersion::encode(out);
        return true;
    }
};
