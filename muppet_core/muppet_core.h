#pragma once
#include <Arduino.h>

extern bool robotInAutoMode;

static constexpr uint32_t MUPPET_CAN_BAUD = 250000;
static constexpr uint8_t  MUPPET_NODE_MAIN   = 0x01;
static constexpr uint8_t  MUPPET_NODE_SENSOR = 0x02;

static constexpr uint32_t OLED_UPDATE_MS = 330;
static constexpr uint32_t PEER_TIMEOUT_MS = 2000;

inline void f32_to_le(float f, uint8_t out[4]) {
  union { float f; uint8_t b[4]; } u;
  u.f = f;
  out[0]=u.b[0]; out[1]=u.b[1]; out[2]=u.b[2]; out[3]=u.b[3];
}
inline float le_to_f32(const uint8_t in[4]) {
  union { float f; uint8_t b[4]; } u;
  u.b[0]=in[0]; u.b[1]=in[1]; u.b[2]=in[2]; u.b[3]=in[3];
  return u.f;
}
