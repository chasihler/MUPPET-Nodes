#pragma once

#include <Arduino.h>
#include "rplidar_c1.h"

static constexpr uint8_t LIDAR_BINS_5DEG = 72;
static constexpr uint8_t LIDAR_MAX_AGE   = 255;

struct LidarBin {
    uint8_t dist;   // encoded distance
    uint8_t age;    // freshness / confidence
};

struct LidarScan5deg {
    LidarBin bins[LIDAR_BINS_5DEG];
    uint8_t  scan_id;
};

struct LidarNearField {
    uint8_t bits[5];   // 36 bits (10° bins), packed LSB-first
};


class LidarScanAggregator5deg {
public:
    void reset();
    void feedPoint(const LidarRawPoint &pt);

    bool hasScan() const;
    bool getScan(LidarScan5deg &out);

    // NEW: Near-field bitmap (36 × 10° bins, 1 m threshold)
    bool getNearField(LidarNearField &out);

private:
    void resetWorkingScan();

    LidarScan5deg working{};
    LidarScan5deg completed{};
    bool hasCompleted = false;

    bool scanActive = false;
};
