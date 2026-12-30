// ASFN · Gonzo diagnostic profile. Define MUPPET_NODE3_LEGACY for the original fusion sketch.
#ifndef MUPPET_NODE3_LEGACY
#include "gonzo3_diag.h"
void setup(){ Gonzo3::begin(); }
void loop(){ Gonzo3::tick(); }
#else
/*
 * MUPPET_Node3_AdvancedSensors_v1.0c.ino
 * ASFN — Advanced Sensor Fusion Node 3
 *
 * Node 3 — Advanced Sensor Fusion (optional node):
 *  - CAN (MCP2515 on Adafruit RP2040 CAN Feather)
 *  - BNO08x IMU #2 (I2C, ARVR Stabilized Game Rotation Vector)
 *  - SparkFun VL53L5CX 4×4 ToF (Qwiic) -> 4×2 compressed grid
 *
 * Listens to Node 2:
 *  - CAN_IMU_HEADING (float32)
 *  - CAN_GPS_STATUS  (speed, heading, pDOP)
 *
 * Publishes:
 *  - CAN_NODE3_LEGACY_HEARTBEAT     (0x470)
 *  - CAN_NODE3_FUSED_HEADING (0x471) : float32 fused heading + mode byte
 *  - CAN_NODE3_FUSION_MODE   (0x472) : mode bitfield (imu1, imu2, gps)
 *  - CAN_NODE3_CAPABILITIES  (0x473) : bitfield of sensors present
 *  - CAN_NODE3_TOF_4x2       (0x474) : 8-byte compressed grid
 *  - CAN_NODE3_SENSOR_FAULT  (0x475) : stale fault bits
 *
 * Node 3 is fully optional. Node 1 can treat it as a plugin module.
 */

// =============================================================
// Debug config
// =============================================================
#define DEBUG_CAN_EN      1
#define DEBUG_FUSION_EN   0
#define DEBUG_IMU_EN      0
#define DEBUG_MISC_EN     1

static bool DEBUG_CAN    = DEBUG_CAN_EN;
static bool DEBUG_FUSION = DEBUG_FUSION_EN;
static bool DEBUG_IMU    = DEBUG_IMU_EN;
static bool DEBUG_MISC   = DEBUG_MISC_EN;

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <stdarg.h>
#include <stdio.h>

#include <Adafruit_MCP2515.h>
#include <Adafruit_BNO08x.h>
#include <SparkFun_VL53L5CX_Library.h>

#include "muppet_core.h"
#include "muppet_can.h"
#include "muppet_can_ids.h"
#include "muppet_version.h"

// =============================================================
// Debug print helper
// =============================================================
static void dbgPrintf(bool enabled, const char *fmt, ...)
{
  if (!enabled) return;

  char buf[160];
  va_list args;
  va_start(args, fmt);
  vsnprintf(buf, sizeof(buf), fmt, args);
  va_end(args);

  Serial.print(buf);
}

#define DBG_CAN(...)      dbgPrintf(DEBUG_CAN,    __VA_ARGS__)
#define DBG_FUSION(...)   dbgPrintf(DEBUG_FUSION, __VA_ARGS__)
#define DBG_IMU(...)      dbgPrintf(DEBUG_IMU,    __VA_ARGS__)
#define DBG_MISC(...)     dbgPrintf(DEBUG_MISC,   __VA_ARGS__)

// =============================================================
// Node 3 CAN IDs
// =============================================================
// Preserve the sketch heartbeat until listeners are checked against shared 0x113.
static constexpr uint16_t CAN_NODE3_LEGACY_HEARTBEAT = 0x470;
static constexpr uint16_t CAN_NODE3_FUSED_HEADING = 0x471;
static constexpr uint16_t CAN_NODE3_FUSION_MODE   = 0x472;
static constexpr uint16_t CAN_NODE3_CAPABILITIES  = 0x473;
static constexpr uint16_t CAN_NODE3_TOF_4x2       = 0x474;
static constexpr uint16_t CAN_NODE3_SENSOR_FAULT  = 0x475;

// Capabilities bitfield
static constexpr uint8_t CAP_IMU2   = 1 << 0;
static constexpr uint8_t CAP_TOF4x2 = 1 << 1;

// Fault bitfield
static constexpr uint8_t FT_IMU2_STALE = 1 << 0;
static constexpr uint8_t FT_TOF_STALE  = 1 << 1;

// =============================================================
// Hardware objects
// =============================================================
Adafruit_MCP2515 CANbus(PIN_CAN_CS);
Adafruit_BNO08x  imu2;

// SparkFun VL53L5CX
SparkFun_VL53L5CX      tof_l5;
VL53L5CX_ResultsData   tofResults;
static bool            tofOK = false;

// =============================================================
// Timing constants
// =============================================================
static constexpr uint32_t HEARTBEAT_MS   = 300;   // ~3.3 Hz
static constexpr uint32_t FUSED_MS       = 50;    // 20 Hz fusion output
static constexpr uint32_t TOF_MS         = 200;   // 5 Hz TOF
static constexpr uint32_t IMU2_MS        = 50;    // 20 Hz IMU2 poll

static constexpr uint32_t IMU_STALE_MS   = 300;
static constexpr uint32_t GPS_STALE_MS   = 700;
static constexpr uint32_t TOF_STALE_MS   = 500;

// GPS quality thresholds
static constexpr uint16_t GPS_MIN_SPEED_MMPS = 100; // require some speed
static constexpr float    GPS_MAX_PDOP       = 5.0f;

// =============================================================
// Runtime state
// =============================================================
// IMU1 from Node2
static float    imu1_heading_deg = 0.0f;
static uint32_t imu1_last_ms     = 0;

// IMU2 local
static float    imu2_heading_deg = 0.0f;
static uint32_t imu2_last_ms     = 0;

// GPS heading from Node2
static float    gps_heading_deg  = 0.0f;
static uint32_t gps_last_ms      = 0;
static bool     gps_good         = false;

// TOF compressed grid
static uint8_t  tof4x2_buf[8]    = {0};
static uint32_t tof_last_data_ms = 0;

// Schedules
static uint32_t lastHB       = 0;
static uint32_t lastFused    = 0;
static uint32_t lastTOF      = 0;
static uint32_t lastFaultTx  = 0;
static uint32_t lastIMU2     = 0;

// Capabilities + Fault maps
static uint8_t node3_caps  = 0;
static uint8_t node3_fault = 0;

// =============================================================
// Helpers
// =============================================================
static float wrapDeg180(float v)
{
  while (v > 180.0f) v -= 360.0f;
  while (v < -180.0f) v += 360.0f;
  return v;
}

static void quatToEuler(float qw, float qx, float qy, float qz,
                        float &roll, float &pitch, float &yaw)
{
  float ysqr = qy*qy;

  float t0 = 2.0f * (qw*qx + qy*qz);
  float t1 = 1.0f - 2.0f * (qx*qx + ysqr);
  roll = atan2f(t0, t1) * 57.29578f;

  float t2 = 2.0f * (qw*qy - qz*qx);
  t2 = constrain(t2, -1.0f, 1.0f);
  pitch = asinf(t2) * 57.29578f;

  float t3 = 2.0f * (qw*qz + qx*qy);
  float t4 = 1.0f - 2.0f * (ysqr + qz*qz);
  yaw = atan2f(t3, t4) * 57.29578f;
}

static float fuseAngles(const float *a, const float *w, int n)
{
  float s = 0.0f, c = 0.0f;
  for (int i = 0; i < n; i++) {
    float r = a[i] * DEG_TO_RAD;
    s += w[i] * sinf(r);
    c += w[i] * cosf(r);
  }
  return wrapDeg180(atan2f(s, c) * RAD_TO_DEG);
}

// =============================================================
// CAN RX dispatcher (Node3 consumes IMU1 + GPS from Node2)
// =============================================================
static void handleCAN(uint16_t id, const uint8_t* data, uint8_t len)
{
  DBG_CAN("[CAN RX] id=0x%03X len=%u\n", id, len);

  if (id == CAN_IMU_HEADING && len >= 4) {
    float f;
    memcpy(&f, data, 4);
    imu1_heading_deg = wrapDeg180(f);
    imu1_last_ms = millis();
    DBG_CAN("[CAN] IMU1=%.2f\n", imu1_heading_deg);
  }

  else if (id == CAN_GPS_STATUS && len >= 8) {
    uint16_t speed   = (uint16_t)(data[0] | (data[1] << 8));
    int32_t  h_raw   = (int32_t)(
      ((uint32_t)data[2]) |
      ((uint32_t)data[3] << 8) |
      ((uint32_t)data[4] << 16) |
      ((uint32_t)data[5] << 24)
    );
    uint16_t pdopRaw = (uint16_t)(data[6] | (data[7] << 8));

    float h_deg = h_raw * 1e-5f;
    float pdop  = pdopRaw * 0.01f;

    bool speed_ok = (speed >= GPS_MIN_SPEED_MMPS);
    bool pdop_ok  = (pdopRaw != 0 && pdop < GPS_MAX_PDOP);

    gps_good        = speed_ok && pdop_ok;
    gps_heading_deg = wrapDeg180(h_deg);
    gps_last_ms     = millis();

    DBG_CAN("[GPS] speed=%u hdg=%.2f pdop=%.2f ok=%d\n",
            speed, gps_heading_deg, pdop, gps_good ? 1 : 0);
  }
}

// =============================================================
// IMU2 polling (Node2-style bounded event drain)
// =============================================================
static void pollIMU2()
{
  sh2_SensorValue_t val;
  uint32_t startUs   = micros();
  uint8_t  processed = 0;

  while (imu2.getSensorEvent(&val)) {

    if (val.sensorId == SH2_ARVR_STABILIZED_GRV) {
      float r,p,y;
      quatToEuler(val.un.arvrStabilizedGRV.real,
                  val.un.arvrStabilizedGRV.i,
                  val.un.arvrStabilizedGRV.j,
                  val.un.arvrStabilizedGRV.k,
                  r,p,y);

      imu2_heading_deg = wrapDeg180(y);
      imu2_last_ms     = millis();

      DBG_IMU("[IMU2] heading=%.2f\n", imu2_heading_deg);
    }

    processed++;
    if (processed >= 3)                      break; // lighter than Node2
    if ((micros() - startUs) > 1500)         break; // under ~1.5 ms
  }
}

// =============================================================
// TOF 4×2 grid (SparkFun VL53L5CX, 4×4 → 4×2)
// =============================================================
//
// Grid semantics (4×2, 8 bytes):
//  - Index 0–3: far row, left→right
//  - Index 4–7: near row, left→right
//  - Each byte = distance_mm / 20, clamped 0–255
//
static void pollTOF()
{
  if (!tofOK) return;
  if (!tof_l5.isDataReady()) return;

  if (!tof_l5.getRangingData(&tofResults)) {
    DBG_MISC("[TOF] getRangingData() failed\n");
    return;
  }

  tof_last_data_ms = millis();

  auto avg2 = [&](uint16_t a, uint16_t b) -> uint16_t {
    return (uint16_t)((a + b) / 2);
  };

  // 4x4 zone mapping - using SparkFun's order (0..15),
  // treat row0+row1 as far, row2+row3 as near.
  uint16_t zraw[8] = {
    avg2(tofResults.distance_mm[0],  tofResults.distance_mm[4]),
    avg2(tofResults.distance_mm[1],  tofResults.distance_mm[5]),
    avg2(tofResults.distance_mm[2],  tofResults.distance_mm[6]),
    avg2(tofResults.distance_mm[3],  tofResults.distance_mm[7]),

    avg2(tofResults.distance_mm[8],  tofResults.distance_mm[12]),
    avg2(tofResults.distance_mm[9],  tofResults.distance_mm[13]),
    avg2(tofResults.distance_mm[10], tofResults.distance_mm[14]),
    avg2(tofResults.distance_mm[11], tofResults.distance_mm[15])
  };

  for (int i = 0; i < 8; i++) {
    uint16_t mm = zraw[i];
    tof4x2_buf[i] = (uint8_t)constrain(mm / 20, 0, 255);
  }

  DBG_MISC("[TOF] 4x2: %u %u %u %u %u %u %u %u\n",
           tof4x2_buf[0], tof4x2_buf[1], tof4x2_buf[2], tof4x2_buf[3],
           tof4x2_buf[4], tof4x2_buf[5], tof4x2_buf[6], tof4x2_buf[7]);
}

// =============================================================
// Fusion logic
// =============================================================
static float computeFusion(uint8_t &modeOut)
{
  uint32_t now = millis();

  bool imu1_ok = (now - imu1_last_ms < IMU_STALE_MS);
  bool imu2_ok = (now - imu2_last_ms < IMU_STALE_MS);
  bool gps_ok  = (gps_good && (now - gps_last_ms < GPS_STALE_MS));

  uint8_t mode = 0;
  if (imu2_ok) mode |= 0b001; // bit0 = IMU2
  if (imu1_ok) mode |= 0b010; // bit1 = IMU1
  if (gps_ok)  mode |= 0b100; // bit2 = GPS
  modeOut = mode;

  DBG_FUSION("[Fusion] imu1=%d imu2=%d gps=%d mode=0x%02X\n",
             imu1_ok ? 1 : 0, imu2_ok ? 1 : 0, gps_ok ? 1 : 0, mode);

  // Single-sensor cases
  if ( imu2_ok && !imu1_ok && !gps_ok) return imu2_heading_deg;
  if (!imu2_ok &&  imu1_ok && !gps_ok) return imu1_heading_deg;

  // Dual IMU
  if (imu1_ok && imu2_ok && !gps_ok) {
    float a[] = { imu1_heading_deg, imu2_heading_deg };
    float w[] = { 0.3f,             0.7f };
    return fuseAngles(a, w, 2);
  }

  // IMU1 + IMU2 + GPS
  if (imu1_ok && imu2_ok && gps_ok) {
    float a[] = { imu1_heading_deg, imu2_heading_deg, gps_heading_deg };
    float w[] = { 0.2f,             0.6f,             0.2f };
    return fuseAngles(a, w, 3);
  }

  // IMU1 + GPS
  if (!imu2_ok && imu1_ok && gps_ok) {
    float a[] = { imu1_heading_deg, gps_heading_deg };
    float w[] = { 0.5f,             0.5f };
    return fuseAngles(a, w, 2);
  }

  // IMU2 + GPS
  if (!imu1_ok && imu2_ok && gps_ok) {
    float a[] = { imu2_heading_deg, gps_heading_deg };
    float w[] = { 0.7f,             0.3f };
    return fuseAngles(a, w, 2);
  }

  // Fallback to IMU2 if everything else fails
  return imu2_heading_deg;
}

// =============================================================
// CAN TX helpers
// =============================================================
static void sendHB()
{
  uint8_t p = 1;
  muppet_can_send(CANbus, CAN_NODE3_LEGACY_HEARTBEAT, &p, 1);
}

static void sendFused(float hdg, uint8_t mode)
{
  uint8_t buf[5];
  memcpy(buf, &hdg, 4);
  buf[4] = mode;
  muppet_can_send(CANbus, CAN_NODE3_FUSED_HEADING, buf, 5);
}

static void sendFusionMode(uint8_t mode)
{
  muppet_can_send(CANbus, CAN_NODE3_FUSION_MODE, &mode, 1);
}

static void sendTOF4x2()
{
  muppet_can_send(CANbus, CAN_NODE3_TOF_4x2, tof4x2_buf, 8);
}

static void sendCapabilities()
{
  muppet_can_send(CANbus, CAN_NODE3_CAPABILITIES, &node3_caps, 1);
}

static void sendFault()
{
  muppet_can_send(CANbus, CAN_NODE3_SENSOR_FAULT, &node3_fault, 1);
}

// =============================================================
// SETUP
// =============================================================
void setup()
{
  Serial.begin(115200);
  delay(4500);

  Serial.println("Node3 ASFN v1.0c starting...");

  // CAN
  if (!muppet_can_begin(CANbus)) {
    Serial.println("CAN FAIL");
  } else {
    Serial.println("CAN OK");
  }

  // I2C
  Wire.begin();
  Wire.setClock(400000); // 400 kHz for VL53L5CX

  // IMU2
  Serial.println("IMU2 init...");
  if (!imu2.begin_I2C()) {
    Serial.println("IMU2 FAIL");
  } else {
    Serial.println("IMU2 OK");
    imu2.enableReport(SH2_ARVR_STABILIZED_GRV, 10000);
    imu2.enableReport(SH2_ACCELEROMETER,          100000); // optional cal info
    imu2.enableReport(SH2_GYROSCOPE_CALIBRATED,   100000); // optional cal info
    node3_caps |= CAP_IMU2;
  }

  // VL53L5CX
  Serial.println("Init VL53L5CX...");
  if (!tof_l5.begin()) {
    Serial.println("VL53L5CX FAIL");
    tofOK = false;
  } else {
    Serial.println("VL53L5CX OK");
    tof_l5.setResolution(4*4);      // 4×4
    tof_l5.setRangingFrequency(5);  // 5 Hz
    tof_l5.startRanging();
    delay(20);                      // allow first frame to settle
    tofOK = true;
    node3_caps |= CAP_TOF4x2;
  }

  // Advertise capabilities once at boot
  Serial.print("Node3 capabilities = 0x");
  Serial.println(node3_caps, HEX);
  sendCapabilities();
}

// =============================================================
// LOOP
// =============================================================
void loop()
{
  uint32_t now = millis();

  // IMU2 polling @ 20 Hz
  if (now - lastIMU2 >= IMU2_MS) {
    lastIMU2 = now;
    pollIMU2();
  }

  // CAN RX (IMU1 + GPS)
  {
    uint16_t id;
    uint8_t  data[8];
    uint8_t  len;
    while ((len = muppet_can_receive(CANbus, id, data, 8))) {
      if (len && id == CAN_NODE_QUERY && !CANbus.packetExtended() && !CANbus.packetRtr()) {
          uint8_t reply[8];
          if (MuppetVersion::respond(3, data, len, reply))
              muppet_can_send(CANbus, CAN_NODE_REPLY, reply, sizeof reply);
      }
      handleCAN(id, data, len);
    }
  }

  // Fusion output @ 20 Hz
  if (now - lastFused >= FUSED_MS) {
    lastFused = now;

    uint8_t mode = 0;
    float fused = computeFusion(mode);

    sendFused(fused, mode);
    sendFusionMode(mode);
  }

  // TOF grid @ 5 Hz
  if (tofOK && (now - lastTOF >= TOF_MS)) {
    lastTOF = now;
    pollTOF();
    sendTOF4x2();
  }

  // Fault map (staleness), limited to ~2 Hz
  if (now - lastFaultTx >= 500) {
    uint8_t f = 0;

    if (now - imu2_last_ms > IMU_STALE_MS)
      f |= FT_IMU2_STALE;
    if (tofOK && (now - tof_last_data_ms > TOF_STALE_MS))
      f |= FT_TOF_STALE;

    node3_fault = f;
    lastFaultTx = now;
    sendFault();
  }

  // Heartbeat
  if (now - lastHB >= HEARTBEAT_MS) {
    lastHB = now;
    sendHB();
  }
}

#endif
