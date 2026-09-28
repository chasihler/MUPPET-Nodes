#include "lidar_scan_5deg.h"

static constexpr uint8_t LIDAR_DECAY_PER_SCAN = 40;

// -----------------------------------------------------------------------------
// Reset all bins (only called on startup or hard reset)
// -----------------------------------------------------------------------------
void LidarScanAggregator5deg::reset()
{
    for (uint8_t i = 0; i < LIDAR_BINS_5DEG; i++) {
        working.bins[i].dist = 255;
        working.bins[i].age  = 0;
    }
    working.scan_id = 0;
    scanActive = false;
    hasCompleted = false;
}

// -----------------------------------------------------------------------------
// Prepare for a new scan (PERSISTENT bins)
// -----------------------------------------------------------------------------
void LidarScanAggregator5deg::resetWorkingScan()
{
    for (uint8_t i = 0; i < LIDAR_BINS_5DEG; i++) {

        LidarBin &b = working.bins[i];

        if (b.age > 0) {
            if (b.age > LIDAR_DECAY_PER_SCAN) {
                b.age -= LIDAR_DECAY_PER_SCAN;
            } else {
                // Fully stale → invalidate
                b.age  = 0;
                b.dist = 255;
            }
        }
    }

    scanActive = true;
}


// -----------------------------------------------------------------------------
// Feed raw lidar point
// -----------------------------------------------------------------------------
void LidarScanAggregator5deg::feedPoint(const LidarRawPoint &pt)
{
    // Start-of-scan boundary
    if (pt.startBit) {
        if (scanActive) {
            completed = working;
            hasCompleted = true;
            working.scan_id++;
        }

        resetWorkingScan();
    }

    // Ignore invalid distances
    if (pt.dist_q2 == 0) return;

    // Angle → bin
    uint16_t angle_deg = pt.angle_q6 / 64;
    uint8_t bin = angle_deg / 5;
    if (bin >= LIDAR_BINS_5DEG) return;

    // Distance → cm
    //uint16_t dist_cm = (pt.dist_q2 * 25) / 100;
    // dist_q2 is Q2 millimeters: actual mm = dist_q2 / 4
    // convert to centimeters: cm = (dist_q2 / 4) / 10 = dist_q2 / 40
    uint16_t dist_cm = pt.dist_q2 / 40;

    if (dist_cm == 0) return;

    uint8_t encoded;
    if (dist_cm > 400) {
        encoded = 255;
    } else {
        encoded = dist_cm / 2;
        if (encoded == 0) encoded = 1;
        if (encoded > 200) encoded = 200;
    }

    // Update bin if closer or previously unknown
    LidarBin &b = working.bins[bin];

    if (b.dist == 255 || encoded < b.dist) {
        b.dist = encoded;
        b.age  = LIDAR_MAX_AGE;   // mark as fresh
    }
}

// -----------------------------------------------------------------------------
// Scan retrieval
// -----------------------------------------------------------------------------
bool LidarScanAggregator5deg::hasScan() const
{
    return hasCompleted;
}

bool LidarScanAggregator5deg::getScan(LidarScan5deg &out)
{
    if (!hasCompleted) return false;
    out = completed;
    hasCompleted = false;
    return true;
}

bool LidarScanAggregator5deg::getNearField(LidarNearField &out)
{
    if (!hasCompleted) return false;

    memset(out.bits, 0, sizeof(out.bits));

    for (uint8_t nf = 0; nf < 36; nf++) {

        uint8_t bin0 = nf * 2;
        uint8_t bin1 = bin0 + 1;

        bool blocked = false;

        const LidarBin &b0 = completed.bins[bin0];
        const LidarBin &b1 = completed.bins[bin1];

        if (b0.age > 0 && b0.dist <= 50) blocked = true;
        if (b1.age > 0 && b1.dist <= 50) blocked = true;

        if (blocked) {
            uint8_t byte = nf / 8;
            uint8_t bit  = nf % 8;
            out.bits[byte] |= (1 << bit);
        }
    }

    return true;
}
