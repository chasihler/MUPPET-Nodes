#pragma once
// Included by the Gonzo Node 2 sketch after the CAN and sensor objects.
namespace SpinRange {
using namespace GonzoSpin;
static VL53L4CD front(&Wire, -1);
static bool sideOK, frontValid;
static uint32_t frontAt, lastResult;
static const char *reason = "pending";
static uint8_t rangeStatus = 255;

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
  frontValid = false;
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

static void poll(uint32_t now) {
  if (!tofOK || now-lastTofMs < 100) return;
  lastTofMs = now;
  uint8_t ready = 0;
  VL53L4CD_Result_t result = {};
  bool pending = false;
  bool valid = false;
  if (!selectMask(1u << frontVL53L4CD)) reason = "mux";
  else if (front.VL53L4CD_CheckForDataReady(&ready) != 0) reason = "ready-io";
  else if (!ready) {
    reason = "waiting";
    pending = frontValid && now-frontAt < 300;
  } else {
    const bool readOK = front.VL53L4CD_GetResult(&result) == 0;
    if (front.VL53L4CD_ClearInterrupt() != 0) reason = "clear-io";
    else if (!readOK) reason = "read-io";
    else {
      // Out of view is a live sensor, but never a usable distance.
      lastResult = now;
      rangeStatus = result.range_status;
      valid = rangeStatus == 0 && result.distance_mm > 0 && result.distance_mm != 0xffff;
      reason = valid ? "valid" : "invalid-range";
    }
  }
  isolate();
  if (pending) return;
  frontValid = valid;
  if (valid) frontAt = now;
  const uint16_t mm = valid ? result.distance_mm : 0xffff;
  uint8_t p[] = {uint8_t(mm),uint8_t(mm >> 8)};
  muppet_can_send(CANbus,CAN_TOF_FRONT,p,2);
}

static uint8_t available(uint32_t now) {
  return (frontValid && now-frontAt < 300 ? SM_TOF_FRONT : 0) |
         (sideOK ? SM_TOF_SIDE : 0);
}
}
