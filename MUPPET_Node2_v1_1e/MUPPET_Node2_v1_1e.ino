/*
 * ============================================================================
 * MUPPET_Node2_Sensor_v1.1e.ino
 *
 * SPIN — Sensor Processing & Integration Node (Node2)
 *
 * Responsibilities:
 *   - Sensor polling (GPS, IMU, ToF)
 *   - Sensor health + fault reporting
 *   - CAN heartbeat + telemetry
 *
 * Side ToF Notes:
 *   - Uses PCA9548 I2C mux
 *   - ONE VL53L4CD driver instance
 *   - PCA port selects which physical sensor exists
 *   - Non-blocking alternating scheduler
 * ============================================================================
 */

// -----------------------------------------------------------------------------
// Debug Controls
// -----------------------------------------------------------------------------
#define DEBUG_CAN     1
#define DEBUG_CANRX   0
#define DEBUG_GPS     0
#define DEBUG_SENSOR  1

// -----------------------------------------------------------------------------
// Robot Setup
// -----------------------------------------------------------------------------
#define MUPPET_ROBOT_PEPE
#include "robots_def.h"

// -----------------------------------------------------------------------------
// Includes
// -----------------------------------------------------------------------------
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MCP2515.h>
#include <SparkFun_Qwiic_Buzzer_Arduino_Library.h>

#include "muppet_core.h"
#include "muppet_can.h"
#include "muppet_can_ids.h"

#if ROBOT_HAS_NAV_GPS
  #include <SparkFun_u-blox_GNSS_Arduino_Library.h>
#endif

#if ROBOT_HAS_TOF_FRONT
  #include <Adafruit_VL53L1X.h>
#endif

#if ROBOT_HAS_IMU
  #include <Adafruit_BNO08x.h>
#endif

// Side ToF (temporary force-on)
#define ROBOT_HAS_TOF_SIDE 1
#if ROBOT_HAS_TOF_SIDE
  #include <vl53l4cd_class.h>
#endif

// -----------------------------------------------------------------------------
// Hardware Objects
// -----------------------------------------------------------------------------
Adafruit_MCP2515 CANbus(PIN_CAN_CS);
QwiicBuzzer      buzzer;

#if ROBOT_HAS_NAV_GPS
SFE_UBLOX_GNSS   myGNSS;
#endif

#if ROBOT_HAS_TOF_FRONT
Adafruit_VL53L1X tof;
#endif

#if ROBOT_HAS_IMU
Adafruit_BNO08x imu;
#endif

// -----------------------------------------------------------------------------
// IMU
// -----------------------------------------------------------------------------

#if ROBOT_HAS_IMU
float imu_yaw_deg            = 0.0f;  // raw yaw (-180..+180)
float imu_pitch_deg          = 0.0f;
float imu_roll_deg           = 0.0f;

float imu_heading_deg        = 0.0f;  // yaw with zero offset
float imu_heading_offset_deg = 0.0f;

static bool imuFastMode = false;

static uint8_t cal_system = 0;
static uint8_t cal_accel  = 0;
static uint8_t cal_gyro   = 0;

static uint32_t lastImuTxMs     = 0;
static uint32_t lastImuTiltTxMs = 0;
static uint32_t lastCalSendMs   = 0;
#endif

#if ROBOT_HAS_IMU
static constexpr uint32_t IMU_TX_MS_NORMAL = 100; // 10 Hz
static constexpr uint32_t IMU_TX_MS_FAST   = 33;  // ~30 Hz
static constexpr uint32_t IMU_TILT_TX_MS   = 200; // 5 Hz
#endif

// -----------------------------------------------------------------------------
// Timing Parameters
// -----------------------------------------------------------------------------
static constexpr uint32_t HEARTBEAT_MS     = 300;
static constexpr uint32_t LED_RX_FLASH_MS  = 30;
static constexpr uint32_t LED_TX_FLASH_MS  = 30;
static constexpr uint32_t GPS_POLL_MS      = 1000;
static constexpr uint32_t TOF_POLL_MS      = 250;
static constexpr uint32_t IR_POLL_MS       = 125;

// -----------------------------------------------------------------------------
// State
// -----------------------------------------------------------------------------
static uint32_t lastHb     = 0;
static uint32_t lastGpsMs = 0;
static uint32_t lastTofMs = 0;
static uint32_t lastIrMs  = 0;

static bool ledRxOn = false;
static bool ledTxOn = false;
static uint32_t ledRxOffTime = 0;
static uint32_t ledTxOffTime = 0;

static bool buzzerOK = false;
static bool gpsOK    = false;
static bool tofOK    = false;

// -----------------------------------------------------------------------------
// Sensor Map + Faults
// -----------------------------------------------------------------------------
uint8_t sensorMap   = 0;
uint8_t sensorFault = 0;

static constexpr uint8_t SM_BUZZER    = 1 << 0;
static constexpr uint8_t SM_GPS       = 1 << 1;
static constexpr uint8_t SM_TOF_FRONT = 1 << 2;
static constexpr uint8_t SM_IMU       = 1 << 3;
static constexpr uint8_t SM_TOF_SIDE  = 1 << 4;

// -----------------------------------------------------------------------------
// PCA + Side ToF
// -----------------------------------------------------------------------------
#define PCAADDR        0x70
#define PCA_TOF_LEFT   2
#define PCA_TOF_RIGHT  3

static void pcaselect(uint8_t i)
{
  if (i > 7) return;
  Wire.beginTransmission(PCAADDR);
  Wire.write(1 << i);
  Wire.endTransmission();
  delayMicroseconds(200);
}

#if ROBOT_HAS_TOF_SIDE
VL53L4CD sideTof(&Wire, -1);

enum SideTofSlot {
  TOF_LEFT = 0,
  TOF_RIGHT
};

static SideTofSlot activeSideTof = TOF_LEFT;

static bool vl53_is_valid(const VL53L4CD_Result_t& r)
{
  return (r.range_status == 0) && (r.distance_mm > 0);
}

static bool initSideTof(uint8_t pca_port)
{
  pcaselect(pca_port);
  delay(5);

  sideTof.begin();
  sideTof.VL53L4CD_Off();
  delay(5);

  if (sideTof.InitSensor() != 0)
    return false;

  sideTof.VL53L4CD_SetRangeTiming(200, 0);
  return (sideTof.VL53L4CD_StartRanging() == 0);
}
#endif

// -----------------------------------------------------------------------------
// CAN Helpers
// -----------------------------------------------------------------------------
static void updateSensorFault(uint8_t bit, bool ok)
{
  if (!ok) sensorFault |= bit;
  else     sensorFault &= ~bit;
  muppet_can_send(CANbus, CAN_NODE2_SENSOR_FAULT, &sensorFault, 1);
}

static void sendIrLeft(uint16_t mm)
{
  uint8_t p[2] = { uint8_t(mm & 0xFF), uint8_t(mm >> 8) };
  muppet_can_send(CANbus, CAN_TOF_LEFT, p, 2);
}

static void sendIrRight(uint16_t mm)
{
  uint8_t p[2] = { uint8_t(mm & 0xFF), uint8_t(mm >> 8) };
  muppet_can_send(CANbus, CAN_TOF_RIGHT, p, 2);
}

static void sendIrLeftInvalid()
{
  uint8_t p[2] = {0xFF, 0xFF};
  muppet_can_send(CANbus, CAN_TOF_LEFT, p, 2);
}

static void sendIrRightInvalid()
{
  uint8_t p[2] = {0xFF, 0xFF};
  muppet_can_send(CANbus, CAN_TOF_RIGHT, p, 2);
}


// -----------------------------------------------------------------------------
// CAN RX Dispatcher (Node2)
// -----------------------------------------------------------------------------
static void onCanFrame(uint16_t id, const uint8_t *data, uint8_t len)
{
#if DEBUG_CANRX
  Serial.print(F("[CAN RX] ID=0x"));
  Serial.print(id, HEX);
  Serial.print(F(" LEN="));
  Serial.println(len);
#endif

  // ----------------------------------------------------------
  // IMU rate control
  // ----------------------------------------------------------
#if ROBOT_HAS_IMU
  if (id == CAN_IMU_CAST_FAST && len >= 1) {
    imuFastMode = (data[0] == 1);
#if DEBUG_CAN
    Serial.print(F("[Node2] IMU rate = "));
    Serial.println(imuFastMode ? F("FAST") : F("NORMAL"));
#endif
    return;
  }

  // ----------------------------------------------------------
  // IMU control (zero heading)
  // ----------------------------------------------------------
  if (id == CAN_IMU_CONTROL && len >= 1) {
    if (data[0] == 2) {  // zero heading
      imu_heading_offset_deg = imu_yaw_deg;

#if DEBUG_CAN
      Serial.print(F("[Node2] IMU heading zeroed, offset="));
      Serial.println(imu_heading_offset_deg, 2);
#endif
    }
    return;
  }
#endif


  // ----------------------------------------------------------
  // Unknown / ignored frames
  // ----------------------------------------------------------
#if DEBUG_CANRX
  Serial.print(F("[Node2] Unhandled CAN ID=0x"));
  Serial.println(id, HEX);
#endif
}

// -----------------------------------------------------------------------------
// Side ToF Poll (NON-BLOCKING, ROUND-ROBIN)
// -----------------------------------------------------------------------------
#if ROBOT_HAS_TOF_SIDE
static void pollSideTof(uint32_t now)
{
  if (now - lastIrMs < IR_POLL_MS)
    return;

  lastIrMs = now;

  uint8_t ready = 0;
  VL53L4CD_Result_t res = {};

  uint8_t pca = (activeSideTof == TOF_LEFT) ? PCA_TOF_LEFT : PCA_TOF_RIGHT;
  pcaselect(pca);

  if (sideTof.VL53L4CD_CheckForDataReady(&ready) != 0 || !ready)
    return;

  sideTof.VL53L4CD_ClearInterrupt();
  sideTof.VL53L4CD_GetResult(&res);

  if (vl53_is_valid(res)) {
    if (activeSideTof == TOF_LEFT) {
      sendIrLeft(res.distance_mm);
#if DEBUG_SENSOR
      Serial.print(F("[ToF-SIDE] L="));
      Serial.println(res.distance_mm);
#endif
    } else {
      sendIrRight(res.distance_mm);
#if DEBUG_SENSOR
      Serial.print(F("[ToF-SIDE] R="));
      Serial.println(res.distance_mm);
#endif
    }
  } else {
    if (activeSideTof == TOF_LEFT) sendIrLeftInvalid();
    else                          sendIrRightInvalid();
  }

  activeSideTof = (activeSideTof == TOF_LEFT) ? TOF_RIGHT : TOF_LEFT;
}
#endif


// -----------------------------------------------------------------------------
// IMU
// -----------------------------------------------------------------------------


#if ROBOT_HAS_IMU
static void quatToEuler(float qw, float qx, float qy, float qz,
                        float &roll_deg, float &pitch_deg, float &yaw_deg)
{
  float ysqr = qy * qy;

  float t0 = +2.0f * (qw * qx + qy * qz);
  float t1 = +1.0f - 2.0f * (qx * qx + ysqr);
  roll_deg = atan2f(t0, t1) * 180.0f / PI;

  float t2 = +2.0f * (qw * qy - qz * qx);
  t2 = constrain(t2, -1.0f, 1.0f);
  pitch_deg = asinf(t2) * 180.0f / PI;

  float t3 = +2.0f * (qw * qz + qx * qy);
  float t4 = +1.0f - 2.0f * (ysqr + qz * qz);
  yaw_deg = atan2f(t3, t4) * 180.0f / PI;
}
#endif

#if ROBOT_HAS_IMU
static void imu_poll()
{
  sh2_SensorValue_t val;
  uint32_t startUs   = micros();
  uint8_t  processed = 0;

  while (imu.getSensorEvent(&val)) {

    switch (val.sensorId) {

      case SH2_ARVR_STABILIZED_GAME_ROTATION_VECTOR:
        quatToEuler(
          val.un.rotationVector.real,
          val.un.rotationVector.i,
          val.un.rotationVector.j,
          val.un.rotationVector.k,
          imu_roll_deg,
          imu_pitch_deg,
          imu_yaw_deg
        );

        if (imu_yaw_deg > 180.0f)  imu_yaw_deg -= 360.0f;
        if (imu_yaw_deg < -180.0f) imu_yaw_deg += 360.0f;

        imu_heading_deg = imu_yaw_deg - imu_heading_offset_deg;

        if (imu_heading_deg > 180.0f)  imu_heading_deg -= 360.0f;
        if (imu_heading_deg < -180.0f) imu_heading_deg += 360.0f;

        cal_system = (val.status & 0x03);
        break;

      case SH2_ACCELEROMETER:
        cal_accel = (val.status & 0x03);
        break;

      case SH2_GYROSCOPE_CALIBRATED:
        cal_gyro = (val.status & 0x03);
        break;
    }

    if (++processed >= 5) break;
    if ((micros() - startUs) > 2000) break;
  }
}
#endif


// -----------------------------------------------------------------------------
// CAN Helpers
// -----------------------------------------------------------------------------

static inline void canTxBlink(uint32_t now)
{
  digitalWrite(LED_BUILTIN, HIGH);
  ledTxOn      = true;
  ledTxOffTime = now + LED_TX_FLASH_MS;
}

#if ROBOT_HAS_IMU
static void sendImuHeading()
{
  uint8_t payload[4];
  f32_to_le(imu_heading_deg, payload);
  muppet_can_send(CANbus, CAN_IMU_HEADING, payload, 4);
}
#endif

#if ROBOT_HAS_IMU
static void sendImuTilt()
{
  int16_t r10 = (int16_t)(imu_roll_deg  * 10.0f);
  int16_t p10 = (int16_t)(imu_pitch_deg * 10.0f);

  uint8_t payload[4];
  payload[0] = r10 & 0xFF;
  payload[1] = r10 >> 8;
  payload[2] = p10 & 0xFF;
  payload[3] = p10 >> 8;

  muppet_can_send(CANbus, CAN_IMU_TILT, payload, 4);
}
#endif

#if ROBOT_HAS_IMU
static void sendImuHealth()
{
  uint8_t buf[8] = {0};

  buf[0] = cal_system;
  buf[1] = cal_accel;
  buf[2] = cal_gyro;

  uint8_t flags = 0;
  flags |= 0x01;                       // IMU present
  if (cal_system >= 2) flags |= 0x02;  // fusion OK
  if (imuFastMode)     flags |= 0x04;  // fast mode
  flags |= 0x08;                       // data fresh (we’re alive)

  buf[3] = flags;

  muppet_can_send(CANbus, CAN_IMU_HEALTH, buf, 8);

#if DEBUG_CAN
  Serial.print(F("[IMU HEALTH] sys="));
  Serial.print(cal_system);
  Serial.print(F(" acc="));
  Serial.print(cal_accel);
  Serial.print(F(" gyr="));
  Serial.print(cal_gyro);
  Serial.print(F(" flags=0x"));
  Serial.println(flags, HEX);
#endif
}
#endif


/*

#if ROBOT_HAS_IMU
else if (id == CAN_IMU_CAST_FAST && len >= 1) {
  imuFastMode = (data[0] == 1);
}

else if (id == CAN_IMU_CONTROL && len >= 1) {
  if (data[0] == 2) { // zero heading
    imu_heading_offset_deg = imu_yaw_deg;
  }
}
#endif

*/


// -----------------------------------------------------------------------------
// Setup
// -----------------------------------------------------------------------------
void setup()
{
  Serial.begin(115200);
  delay(6500);
  Serial.println(F("[Node2] Booting Node2 v1.1d"));

  Wire.begin();
  Wire.setClock(400000);

  if (!muppet_can_begin(CANbus))
    Serial.println(F("[Node2] CAN init FAILED"));
  else
    Serial.println(F("[Node2] CAN init OK"));


#if ROBOT_HAS_IMU
if (!imu.begin_I2C()) {
  updateSensorFault(SM_IMU, false);
  Serial.println("[Node2] IMU Fail");
} else {
  imu.enableReport(SH2_ARVR_STABILIZED_GAME_ROTATION_VECTOR, 10000);
  imu.enableReport(SH2_ACCELEROMETER,        100000);
  imu.enableReport(SH2_GYROSCOPE_CALIBRATED, 100000);

  sensorMap |= SM_IMU;
  updateSensorFault(SM_IMU, true);
  Serial.println("[Node2] IMU Initialized");
}
#endif  


#if ROBOT_HAS_TOF_FRONT
  pcaselect(1);
  if (tof.begin(0x29, &Wire)) {
    tof.setTimingBudget(50);
    tof.startRanging();

    tofOK = true;
    sensorMap |= SM_TOF_FRONT;
    updateSensorFault(SM_TOF_FRONT, true);

    Serial.println(F("[Node2] Front ToF online"));
  } else {
    tofOK = false;
    updateSensorFault(SM_TOF_FRONT, false);
    Serial.println(F("[Node2] Front ToF init FAILED"));
  }
#endif

#if ROBOT_HAS_TOF_SIDE
  Serial.println(F("[Node2] TOF Init Left"));
  bool l = initSideTof(PCA_TOF_LEFT);
  delay(20);
  Serial.println(F("[Node2] TOF Init Right"));
  bool r = initSideTof(PCA_TOF_RIGHT);
  delay(20);

  if (l && r) {
    Serial.println(F("[Node2] Side ToFs online"));
    sensorMap |= SM_TOF_SIDE;
    updateSensorFault(SM_TOF_SIDE, true);
  } else {
    Serial.println(F("[Node2] Side ToF init failed"));
    updateSensorFault(SM_TOF_SIDE, false);
  }
#endif

  Serial.print(F("[Node2] Sensor Map = 0x"));
  Serial.println(sensorMap, HEX);
  muppet_can_send(CANbus, CAN_NODE2_SENSOR_MAP, &sensorMap, 1);
}

// -----------------------------------------------------------------------------
// Main Loop — PRESERVES FULL NODE2 SCHEDULER
// -----------------------------------------------------------------------------
void loop() {
  uint32_t now = millis();

  // ---- CAN RX ----
{
  uint16_t id;
  uint8_t buf[8];
  uint8_t len = muppet_can_receive(CANbus, id, buf, 8);

  if (len > 0) {
    digitalWrite(LED_BUILTIN, HIGH);
    ledRxOn = true;
    ledRxOffTime = now + LED_RX_FLASH_MS;

    onCanFrame(id, buf, len);
  }
}

  // ---- Heartbeat ----
  if (now - lastHb >= HEARTBEAT_MS) {
    lastHb = now;
    uint8_t hb = 0x7F;
    muppet_can_send(CANbus, CAN_NODE2_HEARTBEAT, &hb, 1);
    muppet_can_send(CANbus, CAN_NODE2_SENSOR_MAP, &sensorMap, 1);

  canTxBlink(now);
}

  // ---- GPS ----
#if ROBOT_HAS_NAV_GPS
  if (gpsOK && (now - lastGpsMs >= GPS_POLL_MS)) {
    lastGpsMs = now;
    // (unchanged GPS logic lives here)
  }
#endif

#if ROBOT_HAS_IMU
imu_poll();

uint32_t imuTxInterval = imuFastMode ? IMU_TX_MS_FAST : IMU_TX_MS_NORMAL;
bool imuDidTx = false;

if (now - lastImuTxMs >= imuTxInterval) {
  lastImuTxMs = now;
  sendImuHeading();
  imuDidTx = true;
}

if (now - lastImuTiltTxMs >= IMU_TILT_TX_MS) {
  lastImuTiltTxMs = now;
  sendImuTilt();
  imuDidTx = true;
}

if (now - lastCalSendMs >= 500) {
  lastCalSendMs = now;
  sendImuHealth();
  imuDidTx = true;
}

if (imuDidTx) {
  canTxBlink(now);
}
#endif

// ---- Front ToF ----
#if ROBOT_HAS_TOF_FRONT
pcaselect(1);
if (tofOK && (now - lastTofMs >= TOF_POLL_MS)) {
  lastTofMs = now;

  if (tof.dataReady()) {
    int16_t dist = tof.distance();

    if (dist > 0) {
      uint8_t p[2] = { uint8_t(dist & 0xFF), uint8_t(dist >> 8) };
      muppet_can_send(CANbus, CAN_TOF_FRONT, p, 2);
#if DEBUG_SENSOR
      Serial.print(F("[ToF-FRONT TX] dist="));
      Serial.print(dist);
      Serial.print(F(" mm  payload=["));
      if (p[0] < 0x10) Serial.print('0');
      Serial.print(p[0], HEX);
      Serial.print(' ');
      if (p[1] < 0x10) Serial.print('0');
      Serial.print(p[1], HEX);
      Serial.println(F("]"));
#endif
    } else {
      uint8_t p[2] = {0xFF, 0xFF};
      muppet_can_send(CANbus, CAN_TOF_FRONT, p, 2);
#if DEBUG_SENSOR
      Serial.println(F("[ToF-FRONT TX] INVALID  payload=[FF FF]"));
#endif
    }

    tof.clearInterrupt();
  }
}
#endif


  // ---- Side ToF ----
#if ROBOT_HAS_TOF_SIDE
  pollSideTof(now);
#endif

  // ---- LED decay ----
  if (ledRxOn && now >= ledRxOffTime) {
    ledRxOn = false;
    if (!ledTxOn) digitalWrite(LED_BUILTIN, LOW);
  }
    if (ledTxOn && now >= ledTxOffTime) {
    ledTxOn = false;
    if (!ledRxOn) digitalWrite(LED_BUILTIN, LOW);
  }
}
