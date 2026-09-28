#include "rplidar_c1.h"

// ============================================================================
//  RPLidar C1 — Non-blocking, budgeted parser with ring buffer
//  Implementation file
// ============================================================================

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

bool RPLidarC1::begin(HardwareSerial &serialdev)
{
    serial = &serialdev;
    serial->end();
    serial->begin(RPLIDAR_SERIAL_BAUDRATE);
    return true;
}

void RPLidarC1::end()
{
    if (serial) {
        serial->end();
        serial = nullptr;
    }
}

void RPLidarC1::start()
{
    if (!serial) return;

    // RPLIDAR START SCAN: A5 20
    serial->write(0xA5);
    serial->write(0x20);
}

void RPLidarC1::stop()
{
    if (!serial) return;

    // RPLIDAR STOP: A5 25
    serial->write(0xA5);
    serial->write(0x25);
}


void RPLidarC1::poll(uint32_t budget_us)
{
    if (!serial) return;

    uint32_t start = micros();

    while (serial->available()) {
        feedByte(static_cast<uint8_t>(serial->read()));

        if ((micros() - start) >= budget_us) {
            break;
        }
    }
}

bool RPLidarC1::hasPoint() const
{
    return ring_count > 0;
}

bool RPLidarC1::getPoint(LidarRawPoint &out)
{
    return popPoint(out);
}

// ---------------------------------------------------------------------------
// Diagnostics
// ---------------------------------------------------------------------------

uint32_t RPLidarC1::getFramingErrors() const
{
    return framingErrors;
}

uint32_t RPLidarC1::getRingOverflows() const
{
    return ring_overflows;
}

uint8_t RPLidarC1::getRingHighWater() const
{
    return ring_high_water;
}

// ---------------------------------------------------------------------------
// Ring buffer helpers
// ---------------------------------------------------------------------------

void RPLidarC1::pushPoint(const LidarRawPoint &pt)
{
    if (ring_count < RPLIDAR_RING_SIZE) {
        ring[ring_head] = pt;
        ring_head = (ring_head + 1) % RPLIDAR_RING_SIZE;
        ring_count++;

        if (ring_count > ring_high_water) {
            ring_high_water = ring_count;
        }
    } else {
        ring_overflows++;
    }
}

bool RPLidarC1::popPoint(LidarRawPoint &out)
{
    if (ring_count == 0) {
        return false;
    }

    out = ring[ring_tail];
    ring_tail = (ring_tail + 1) % RPLIDAR_RING_SIZE;
    ring_count--;
    return true;
}

// ---------------------------------------------------------------------------
// Byte-fed protocol parser (non-blocking)
// ---------------------------------------------------------------------------

void RPLidarC1::feedByte(uint8_t b)
{
    switch (state) {

    case WAIT_SYNC_0: {
        uint8_t tmp = (b >> 1);
        if (((tmp ^ b) & 0x1) == 0) {
            return;
        }
        nodebuf[0] = b;
        recvPos = 1;
        state = WAIT_SYNC_1;
        break;
    }

    case WAIT_SYNC_1:
        if (!(b & RPLIDAR_RESP_MEASUREMENT_CHECKBIT)) {
            state = WAIT_SYNC_0;
            framingErrors++;
            return;
        }
        nodebuf[1] = b;
        recvPos = 2;
        state = READ_PAYLOAD;
        break;

    case READ_PAYLOAD:
        nodebuf[recvPos++] = b;

        if (recvPos == sizeof(rplidar_measurement_node_t)) {

            auto *node =
                reinterpret_cast<rplidar_measurement_node_t *>(nodebuf);

            LidarRawPoint pt;
            pt.dist_q2  = node->distance_q2;
            pt.angle_q6 =
                (node->angle_q6_checkbit >>
                 RPLIDAR_RESP_MEASUREMENT_ANGLE_SHIFT);
            pt.quality  =
                (node->sync_quality >>
                 RPLIDAR_RESP_MEASUREMENT_QUALITY_SHIFT);
            pt.startBit =
                (node->sync_quality &
                 RPLIDAR_RESP_MEASUREMENT_SYNCBIT);

            pushPoint(pt);

            state = WAIT_SYNC_0;
        }
        break;
    }
}
