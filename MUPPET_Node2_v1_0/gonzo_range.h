#pragma once
#include "gonzo_range_health.h"
// Included by the Gonzo Node 2 sketch after the CAN and sensor objects.
namespace SpinRange {
using namespace GonzoSpin;
static VL53L4CD front(&Wire, -1);
static bool sideOK, frontHealthy;
static uint32_t lastResult, statusAt;
static uint8_t lastQuality = 255, lastRaw = 255;
static GonzoRangeHealth::Quality quality = GonzoRangeHealth::Fault;
static const char *reason = "pending";
static uint8_t rangeStatus = 255;
static uint16_t sampleSequence = 0;

static bool selectMask(uint8_t mask) {
  Wire.beginTransmission(pca9548a);
  Wire.write(mask);
  if (Wire.endTransmission() != 0) return false;
  return Wire.requestFrom(pca9548a, uint8_t(1)) == 1 && Wire.read() == mask;
}

static bool isolate() { return selectMask(0); }

// Read the model before invoking a driver. Leave all channels off between uses.
static uint16_t model(uint8_t port) {
  if (port >= 8 || !selectMask(1u << port)) return 0;
  Wire.beginTransmission(0x29);
  Wire.write(0x01);
  Wire.write(0x0F);
  if (Wire.endTransmission(false) != 0 ||
      Wire.requestFrom(uint8_t(0x29), uint8_t(2)) != 2) return 0;
  const uint16_t high = Wire.read();
  return (high << 8) | Wire.read();
}

static uint16_t beginFront() {
  frontHealthy = false;
  quality = GonzoRangeHealth::Fault;
  rangeStatus = 255;
  const uint16_t id = model(frontVL53L4CD);
  tofOK = id == 0xEBAA && front.begin() == 0 &&
          front.InitSensor() == 0 && front.VL53L4CD_SetRangeTiming(50,0) == 0 &&
          front.VL53L4CD_StartRanging() == 0;
  isolate();
  lastResult = millis();
  reason = tofOK ? "waiting" : id == 0xEBAA ? "init" : "model/mux";
  return id;
}

static uint16_t checkSide() {
  const uint16_t id = model(unmountedVL53L1X);
  sideOK = id == 0xEACC;
  isolate();
  return id;
}

// Report at change or once per second, no request/response traffic required.
static void publishStatus(uint32_t now, bool paired=false) {
  if (!paired && lastQuality == quality && lastRaw == rangeStatus && now-statusAt < 1000) return;
  const uint8_t p[] = {uint8_t(paired?2:1), uint8_t(quality), rangeStatus};
  muppet_can_send(CANbus,CAN_TOF_FRONT_STATUS,p,sizeof p);
  statusAt = now;
  lastQuality = quality;
  lastRaw = rangeStatus;
}

// Publish the complete result first so a current Node 1 never has to associate
// quality/raw with a different CAN frame. Legacy distance/status follow unchanged.
static void publishSample(uint16_t mm) {
  const uint16_t seq = sampleSequence++;
  const uint8_t p[] = {1, uint8_t(mm), uint8_t(mm >> 8), uint8_t(quality),
                       rangeStatus, uint8_t(seq), uint8_t(seq >> 8), 0};
  muppet_can_send(CANbus, CAN_TOF_FRONT_SAMPLE, p, sizeof p);
}

static void poll(uint32_t now) {
  if (now-lastTofMs < 100) return;
  lastTofMs = now;
  if (!tofOK) {
    frontHealthy = false;
    quality = GonzoRangeHealth::Fault;
    rangeStatus = 255;
    publishSample(0xffff); // Explicit atomic fault; legacy v1 status cadence retained.
    publishStatus(now);
    return;
  }
  uint8_t ready = 0;
  VL53L4CD_Result_t result = {};
  bool pending = false, sampleOK = false;
  if (!selectMask(1u << frontVL53L4CD)) reason = "mux";
  else if (front.VL53L4CD_CheckForDataReady(&ready) != 0) reason = "ready-io";
  else if (!ready) {
    reason = "waiting";
    pending = frontHealthy && now-lastResult < 300;
  } else {
    const bool readOK = front.VL53L4CD_GetResult(&result) == 0;
    if (front.VL53L4CD_ClearInterrupt() != 0) reason = "clear-io";
    else if (!readOK) reason = "read-io";
    else sampleOK = true;
  }
  if (!isolate()) {
    reason = "isolate-io";
    pending = sampleOK = false;
  }
  if (pending) return;
  rangeStatus = sampleOK ? result.range_status : 255;
  quality = GonzoRangeHealth::classify(sampleOK, rangeStatus, result.distance_mm);
  if (sampleOK) {
    lastResult = now;
    reason = quality == GonzoRangeHealth::Measured ? "valid" :
             quality == GonzoRangeHealth::BeyondRange ? "beyond-range/weak-return" :
             quality == GonzoRangeHealth::OtherInvalid ? "invalid-range" : "sensor-fault";
  }
  frontHealthy = GonzoRangeHealth::healthy(quality);
  const uint16_t mm = quality == GonzoRangeHealth::Measured ? result.distance_mm : 0xffff;
  uint8_t p[] = {uint8_t(mm),uint8_t(mm >> 8)};
  publishSample(mm);
  publishStatus(now,true); // v2 precedes exactly this legacy sample
  muppet_can_send(CANbus,CAN_TOF_FRONT,p,2);
}

static uint8_t available(uint32_t now) {
  return (frontHealthy && now-lastResult < 300 ? SM_TOF_FRONT : 0) |
         (sideOK ? SM_TOF_SIDE : 0);
}
}
