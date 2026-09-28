#pragma once

#include <Arduino.h>

// ============================================================================
//  RPLidar C1 — Non-blocking, budgeted parser with ring buffer
//  Header file (self-contained)
// ============================================================================

// ---------------------------------------------------------------------------
// RPLIDAR C1 measurement packet (packed, protocol-level)
// ---------------------------------------------------------------------------
struct rplidar_measurement_node_t {
    uint8_t  sync_quality;
    uint16_t angle_q6_checkbit;
    uint16_t distance_q2;
} __attribute__((packed));

// ---------------------------------------------------------------------------
// Protocol constants
// ---------------------------------------------------------------------------
static constexpr uint8_t RPLIDAR_RESP_MEASUREMENT_CHECKBIT      = 0x01;
static constexpr uint8_t RPLIDAR_RESP_MEASUREMENT_SYNCBIT       = 0x01;
static constexpr uint8_t RPLIDAR_RESP_MEASUREMENT_ANGLE_SHIFT   = 1;
static constexpr uint8_t RPLIDAR_RESP_MEASUREMENT_QUALITY_SHIFT = 2;

static constexpr uint32_t RPLIDAR_SERIAL_BAUDRATE = 460800;

// ---------------------------------------------------------------------------
// Raw output point (fixed-point)
// ---------------------------------------------------------------------------
struct LidarRawPoint {
    uint16_t angle_q6;   // angle * 64
    uint16_t dist_q2;    // distance * 4
    uint8_t  quality;
    bool     startBit;
};

// ============================================================================
//  RPLidarC1 parser class
// ============================================================================
class RPLidarC1 {
public:
    // Lifecycle
    bool begin(HardwareSerial &serial);
    void end();

    // Scan control
    void start();
    void stop();

    // Non-blocking poll
    void poll(uint32_t budget_us);

    // Point retrieval
    bool hasPoint() const;
    bool getPoint(LidarRawPoint &out);

    // Diagnostics
    uint32_t getFramingErrors() const;
    uint32_t getRingOverflows() const;
    uint8_t  getRingHighWater() const;

private:
    void feedByte(uint8_t b);
    void pushPoint(const LidarRawPoint &pt);
    bool popPoint(LidarRawPoint &out);

    HardwareSerial *serial = nullptr;

    enum ParseState {
        WAIT_SYNC_0,
        WAIT_SYNC_1,
        READ_PAYLOAD
    };

    ParseState state = WAIT_SYNC_0;
    uint8_t recvPos = 0;
    uint8_t nodebuf[sizeof(rplidar_measurement_node_t)];

    uint32_t framingErrors = 0;

    static constexpr uint8_t RPLIDAR_RING_SIZE = 16;
    LidarRawPoint ring[RPLIDAR_RING_SIZE];
    uint8_t ring_head = 0;
    uint8_t ring_tail = 0;
    uint8_t ring_count = 0;

    uint32_t ring_overflows = 0;
    uint8_t  ring_high_water = 0;
};
