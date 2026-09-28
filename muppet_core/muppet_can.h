#pragma once
#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_MCP2515.h>
#include "muppet_core.h"

// -----------------------------------------------------------------------------
// Initialize CAN (RP2040 + MCP2515)
//
// Backward compatible:
//   muppet_can_begin(mcp)            → uses default SPI (legacy)
//   muppet_can_begin(mcp, SPI1)      → explicitly select SPI bus
//   muppet_can_begin(mcp, nullptr)   → SPI already initialized by caller
// -----------------------------------------------------------------------------

inline bool muppet_can_begin(Adafruit_MCP2515 &mcp)
{
    // Force SPI pins explicitly (mbed is strict)
    SPI.begin();
    delay(5);

    return mcp.begin(MUPPET_CAN_BAUD);
}
// -----------------------------------------------------------------------------
// Send standard 11-bit CAN frame (safe for all IDs < 0x7FF)
// -----------------------------------------------------------------------------
inline bool muppet_can_send(Adafruit_MCP2515 &mcp,
                            uint16_t std_id,
                            const uint8_t *data,
                            uint8_t len)
{
    if (len > 8) len = 8;

    std_id &= 0x7FF;

    mcp.beginPacket(std_id);
    for (uint8_t i = 0; i < len; i++) {
        mcp.write(data[i]);
    }

    return mcp.endPacket();
}

// -----------------------------------------------------------------------------
// Send float LE
// -----------------------------------------------------------------------------
inline bool muppet_can_send_f32(Adafruit_MCP2515 &mcp,
                                uint16_t id,
                                float value)
{
    uint8_t b[4];
    f32_to_le(value, b);
    return muppet_can_send(mcp, id, b, 4);
}

// -----------------------------------------------------------------------------
// Receive CAN frame
// -----------------------------------------------------------------------------
inline uint8_t muppet_can_receive(Adafruit_MCP2515 &mcp,
                                  uint16_t &id,
                                  uint8_t *buf,
                                  uint8_t maxlen)
{
    int size = mcp.parsePacket();
    if (size <= 0) return 0;

    id = mcp.packetId() & 0x7FF;
    uint8_t n = min((uint8_t)size, maxlen);

    for (uint8_t i = 0; i < n; i++) {
        buf[i] = (uint8_t)mcp.read();
    }

    return n;
}